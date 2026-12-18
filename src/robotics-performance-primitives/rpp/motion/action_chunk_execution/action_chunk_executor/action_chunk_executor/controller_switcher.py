# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Asynchronous, verified ros2_control controller switching."""

from __future__ import annotations

import threading
import time
from typing import Optional

from controller_manager_msgs.srv import ConfigureController
from controller_manager_msgs.srv import ListHardwareComponents
from controller_manager_msgs.srv import ListControllers
from controller_manager_msgs.srv import LoadController
from controller_manager_msgs.srv import SwitchController
from controller_manager_msgs.srv import UnloadController
from rclpy.callback_groups import CallbackGroup
from rclpy.duration import Duration
from rclpy.node import Node
from std_srvs.srv import SetBool
from std_srvs.srv import Trigger


class ControllerSwitchCoordinator:
    """Serialize controller-manager operations and verify lifecycle state.

    The coordinator never blocks a ROS callback waiting for a service. It first
    reads controller state, switches only controllers that need a transition,
    then re-reads state before reporting the motion controllers as active.

    At most one service operation (``_operation_kind``) is in flight. Methods
    suffixed ``_locked`` must be called with ``_lock`` held.
    """

    # Optional SetBool providers, also used in operation names and log messages.
    _DIFF_IK = "differential-IK"
    _VELOCITY_SHAPING = "velocity shaping"
    _ENABLE_REQUEST_TIMEOUT_S = 2.0

    def __init__(
        self,
        node: Node,
        controller_manager_name: str,
        motion_controllers: list[str],
        conflicting_controllers: list[str],
        diff_ik_enable_service: str,
        velocity_shaping_enable_service: str,
        recovery_service: str,
        recovery_settle_s: float,
        callback_group: CallbackGroup,
        diff_ik_feedback_required: bool = False,
        velocity_shaping_feedback_required: bool = False,
        switch_timeout_s: float = 1.0,
        state_refresh_s: float = 1.0,
        retry_backoff_s: float = 0.5,
        recovery_timeout_s: float = 30.0,
    ) -> None:
        """Create service clients for a preloaded/configured controller set.

        Readiness is reported as soon as the controllers and the feedback are verified.
        """
        self._node = node
        self._controllers = tuple(dict.fromkeys(motion_controllers))
        self._conflicting_controllers = tuple(
            dict.fromkeys(conflicting_controllers)
        )
        self._switch_timeout_s = float(switch_timeout_s)
        self._state_refresh_s = float(state_refresh_s)
        self._retry_backoff_s = float(retry_backoff_s)
        self._recovery_settle_s = float(recovery_settle_s)
        self._recovery_timeout_s = float(recovery_timeout_s)
        self._diff_ik_feedback_required = bool(diff_ik_feedback_required)
        self._velocity_shaping_feedback_required = bool(
            velocity_shaping_feedback_required
        )

        manager = controller_manager_name.rstrip("/") or "/controller_manager"
        self._manager_name = manager
        self._switch_client = node.create_client(
            SwitchController,
            f"{manager}/switch_controller",
            callback_group=callback_group,
        )
        self._list_client = node.create_client(
            ListControllers,
            f"{manager}/list_controllers",
            callback_group=callback_group,
        )
        self._hardware_list_client = node.create_client(
            ListHardwareComponents,
            f"{manager}/list_hardware_components",
            callback_group=callback_group,
        )
        self._diff_ik_client = (
            node.create_client(SetBool, diff_ik_enable_service, callback_group=callback_group)
            if diff_ik_enable_service
            else None
        )
        self._velocity_shaping_client = (
            node.create_client(
                SetBool,
                velocity_shaping_enable_service,
                callback_group=callback_group,
            )
            if velocity_shaping_enable_service
            else None
        )
        self._recovery_client = (
            node.create_client(Trigger, recovery_service, callback_group=callback_group)
            if recovery_service
            else None
        )
        self._configure_client = node.create_client(
            ConfigureController,
            f"{manager}/configure_controller",
            callback_group=callback_group,
        )
        self._load_client = node.create_client(
            LoadController,
            f"{manager}/load_controller",
            callback_group=callback_group,
        )
        self._unload_client = node.create_client(
            UnloadController,
            f"{manager}/unload_controller",
            callback_group=callback_group,
        )

        self._lock = threading.Lock()
        self._desired_active = False
        self._desired_diff_ik = False
        self._states: Optional[dict[str, str]] = None
        self._operation_kind: Optional[str] = None
        self._operation_started = 0.0
        self._last_state_update = 0.0
        self._next_retry = 0.0
        self._last_service_warning = 0.0
        self._last_warning_message = ""
        self._last_warning_time = 0.0
        self._feedback_warning_times: dict[str, float] = {}
        self._last_logged_status: Optional[tuple] = None
        self._diff_ik_enabled = False
        self._velocity_shaping_enabled = False
        self._diff_ik_requested = None
        self._velocity_shaping_requested = None
        self._diff_ik_request_deadline = 0.0
        self._velocity_shaping_request_deadline = 0.0
        self._enable_request_generation = 0
        self._diff_ik_owned = False
        self._release_diff_ik_after_disable = False
        self._diff_ik_feedback_received = not self._diff_ik_feedback_required
        self._velocity_shaping_feedback_received = (
            not self._velocity_shaping_feedback_required
        )
        self._recovery_attempted = False
        self._recovery_completed = False
        self._recovery_check_pending = False
        self._recovery_failure_message = ""
        self._controllers_verified_active = False
        self._activation_blocked = False
        self._activation_block_reason = ""
        self._runtime_recovery_required = False
        self._lifecycle_engaged = False
        self._release_controllers_requested = False
        self._startup_probe_pending = True
        self._active_since = 0.0
        self._reload_queue: list[str] = []
        self._reload_states: dict[str, str] = {}

    # Public interface.

    @property
    def managed(self) -> bool:
        """Return whether controller lifecycle management is enabled."""
        return bool(
            self._controllers
            or self._diff_ik_client is not None
            or self._velocity_shaping_client is not None
        )

    @property
    def manager_name(self) -> str:
        """Return the configured controller-manager namespace."""
        return self._manager_name

    def request_active(
        self,
        active: bool,
        *,
        release_controllers: bool = False,
        release_diff_ik: bool = False,
    ) -> None:
        """Set the desired controller state and begin convergence asynchronously."""
        if not self.managed:
            return
        with self._lock:
            restart_activation = active and (
                not self._desired_active
                or not self._desired_diff_ik
                or getattr(self, '_activation_blocked', False)
            )
            self._desired_diff_ik = bool(active)
            self._desired_active = bool(active)
            self._release_controllers_requested = bool(release_controllers)
            # An explicit stop must reconverge provider state even when we were
            # already idle: an external routine (e.g. homing) may have enabled
            # IK/shaping.
            self._lifecycle_engaged = True
            if active:
                self._diff_ik_owned = True
                self._release_diff_ik_after_disable = False
                if restart_activation:
                    self._reset_activation_session_locked()
                    self._reset_enable_request_locked(self._DIFF_IK)
                    self._reset_enable_request_locked(self._VELOCITY_SHAPING)
            else:
                self._controllers_verified_active = False
                if release_diff_ik:
                    self._release_diff_ik_locked()
        self.poll()

    def prepare(self) -> None:
        """Start a fresh activation session after an explicit prepare request."""
        if not self.managed:
            return
        with self._lock:
            preserve_diff_ik = self._desired_active and self._desired_diff_ik
            self._desired_active = True
            self._release_controllers_requested = False
            if not preserve_diff_ik:
                self._desired_diff_ik = False
                self._diff_ik_owned = False
                self._release_diff_ik_after_disable = False
            self._reset_activation_session_locked()
            self._lifecycle_engaged = True
            self._next_retry = 0.0
            self._active_since = 0.0
        self.poll()

    def startup_probe(self, prepare: bool = True) -> None:
        """Probe controller state, optionally preparing the legacy idle baseline."""
        if self.managed and prepare:
            with self._lock:
                self._desired_active = True
                self._desired_diff_ik = False
                self._lifecycle_engaged = True
        self.poll()

    def is_active(self) -> bool:
        """Return ``True`` only after all motion controllers are verified active."""
        if not self.managed:
            return True
        with self._lock:
            active = self._motion_path_verified_locked()
            became_ready = active and self._active_since == 0.0
            if not active:
                self._active_since = 0.0
            elif became_ready:
                self._active_since = time.monotonic()
        if became_ready:
            self._node.get_logger().info(
                "Motion path ready: controllers and required feedback verified"
            )
        return active

    def is_inactive(self) -> bool:
        """Return whether no managed motion controller is currently active."""
        if not self.managed:
            return True
        with self._lock:
            states = None if self._states is None else dict(self._states)
            operation_kind = self._operation_kind
        return (
            operation_kind != "switch_activate"
            and states is not None
            and all(states.get(name) != "active" for name in self._controllers)
            and not self._diff_ik_enabled
            and not self._velocity_shaping_enabled
        )

    def status(self) -> str:
        """Return a concise lifecycle status for executor diagnostics."""
        with self._lock:
            states = self._states
            state_text = "unknown" if states is None else ", ".join(
                f"{name}={states.get(name, 'missing')}"
                for name in self._controllers
            )
            return (
                f"desired_active={self._desired_active} "
                f"operation={self._operation_kind or 'idle'}"
                + (
                    f"({time.monotonic() - self._operation_started:.1f}s) "
                    if self._operation_kind
                    else " "
                )
                + f"controllers=[{state_text}] "
                f"velocity_shaping={self._velocity_shaping_enabled} "
                f"diff_ik={self._diff_ik_enabled} "
                f"activation_blocked={self._activation_blocked} "
                f"block_reason={self._activation_block_reason or 'none'} "
                f"recovery_required={self._runtime_recovery_required} "
                f"recovery_attempted={self._recovery_attempted} "
                f"recovery_completed={self._recovery_completed} "
                f"retry_in_s={max(0.0, self._next_retry - time.monotonic()):.1f}"
            )

    def update_diff_ik_state(self, enabled: bool) -> None:
        """Accept authoritative Diff-IK state feedback from its provider."""
        with self._lock:
            was_enabled = self._diff_ik_feedback_received and self._diff_ik_enabled
            self._diff_ik_feedback_received = True
            self._diff_ik_enabled = bool(enabled)
            if self._diff_ik_requested == bool(enabled):
                self._reset_enable_request_locked(self._DIFF_IK)
            if not enabled and self._release_diff_ik_after_disable:
                self._diff_ik_owned = False
                self._release_diff_ik_after_disable = False
            should_reactivate = (
                not enabled
                and self._desired_active
                and self._desired_diff_ik
            )
        if should_reactivate:
            self._report_inactive_feedback('Differential-IK', was_enabled)
            self.poll()

    def update_velocity_shaping_state(self, enabled: bool) -> None:
        """Accept authoritative velocity-shaping state feedback."""
        with self._lock:
            was_enabled = (
                self._velocity_shaping_feedback_received
                and self._velocity_shaping_enabled
            )
            self._velocity_shaping_feedback_received = True
            self._velocity_shaping_enabled = bool(enabled)
            if self._velocity_shaping_requested == bool(enabled):
                self._reset_enable_request_locked(self._VELOCITY_SHAPING)
            should_reactivate = not enabled and self._desired_active
        if should_reactivate:
            self._report_inactive_feedback('Velocity shaping', was_enabled)
            self.poll()

    # Lifecycle state machine.

    def poll(self) -> None:
        """Advance the non-blocking list/switch/verify state machine."""
        if not self.managed:
            return

        now = time.monotonic()
        with self._lock:
            enable_request_timed_out = self._expire_enable_request_locked(now)
            recovery_timed_out = self._expire_recovery_locked(now)
            if not recovery_timed_out and (
                self._operation_kind is not None or now < self._next_retry
            ):
                return
            step = self._next_step_locked(now)
            desired_diff_ik = self._desired_diff_ik
            states = {} if self._states is None else dict(self._states)

        if recovery_timed_out:
            self._warn(
                "Hardware recovery timed out; activation is blocked until a new "
                "prepare request"
            )
        elif enable_request_timed_out:
            self._warn(
                f"{enable_request_timed_out} enable request timed out; "
                "retrying without trusting a late response"
            )
        elif step == "probe_hardware":
            self._check_hardware_before_recovery()
        elif step == "list":
            self._request_controller_states()
        elif step == "activate":
            self._converge_active(states, desired_diff_ik, now)
        elif step == "deactivate":
            self._converge_inactive(states)

    def _next_step_locked(self, now: float) -> str:
        """Select the next convergence step, or ``""`` when there is none."""
        if not self._desired_active:
            if not self._lifecycle_engaged and not self._startup_probe_pending:
                return ""
        elif self._activation_blocked:
            return ""
        elif self._runtime_recovery_required:
            return "probe_hardware"
        states_stale = (
            self._states is None
            or now - self._last_state_update >= self._state_refresh_s
        )
        if self._controllers and states_stale:
            return "list"
        return "activate" if self._desired_active else "deactivate"

    def _expire_enable_request_locked(self, now: float) -> str:
        """Abandon a timed-out SetBool request; return its provider or ``""``."""
        if self._operation_kind == "enable_" + self._DIFF_IK:
            description = self._DIFF_IK
            deadline = self._diff_ik_request_deadline
        elif self._operation_kind == "enable_" + self._VELOCITY_SHAPING:
            description = self._VELOCITY_SHAPING
            deadline = self._velocity_shaping_request_deadline
        else:
            return ""
        if deadline <= 0.0 or now < deadline:
            return ""
        self._operation_kind = None
        # Invalidate the request so a late response cannot be trusted.
        self._enable_request_generation += 1
        self._reset_enable_request_locked(description)
        self._drop_enable_state_locked(description)
        self._next_retry = now + self._retry_backoff_s
        return description

    def _expire_recovery_locked(self, now: float) -> bool:
        """Block activation when hardware recovery exceeded its timeout."""
        if (
            self._operation_kind != "recover_hardware"
            or now - self._operation_started < self._recovery_timeout_s
        ):
            return False
        self._operation_kind = None
        self._block_activation_locked("hardware recovery timed out; prepare required")
        self._runtime_recovery_required = False
        self._next_retry = now + self._retry_backoff_s
        return True

    def _converge_active(
        self, states: dict[str, str], desired_diff_ik: bool, now: float
    ) -> None:
        """Activate motion controllers, then arm the motion providers."""
        missing = [name for name in self._controllers if name not in states]
        if missing:
            self._warn(
                "Motion controller(s) are not loaded/configured: " + ", ".join(missing)
            )
            with self._lock:
                self._states = None
                self._next_retry = now + self._retry_backoff_s
            return

        activate = [name for name in self._controllers if states.get(name) != "active"]
        deactivate = [
            name for name in self._conflicting_controllers if states.get(name) == "active"
        ]
        if activate or deactivate:
            self._request_switch(activate, deactivate)
            return
        self._arm_motion_providers(desired_diff_ik)

    def _arm_motion_providers(self, desired_diff_ik: bool) -> None:
        """Release an unwanted Diff-IK claim, then arm shaping before Diff-IK."""
        if (
            self._diff_ik_owned
            and not desired_diff_ik
            and self._request_enable_service(self._diff_ik_client, False, self._DIFF_IK)
        ):
            return
        if self._request_enable_service(
            self._velocity_shaping_client, True, self._VELOCITY_SHAPING
        ):
            return
        if self._diff_ik_owned and desired_diff_ik:
            self._request_enable_service(self._diff_ik_client, True, self._DIFF_IK)

    def _converge_inactive(self, states: dict[str, str]) -> None:
        """Disarm the motion providers, then release controllers if requested."""
        if self._request_enable_service(self._diff_ik_client, False, self._DIFF_IK):
            return
        if self._request_enable_service(
            self._velocity_shaping_client, False, self._VELOCITY_SHAPING
        ):
            return
        deactivate = (
            [name for name in self._controllers if states.get(name) == "active"]
            if self._release_controllers_requested
            else []
        )
        if deactivate:
            self._request_switch([], deactivate)
            return
        with self._lock:
            self._lifecycle_engaged = False

    def _motion_path_verified_locked(self) -> bool:
        """Return whether controllers and every required provider are verified."""
        session_open = (
            self._desired_active
            and not self._activation_blocked
            and not self._runtime_recovery_required
            and self._operation_kind != "switch_deactivate"
        )
        states = self._states
        controllers_active = states is not None and all(
            states.get(name) == "active" for name in self._controllers
        )
        return session_open and controllers_active and self._providers_ready_locked()

    def _providers_ready_locked(self) -> bool:
        """Return whether the optional IK and shaping providers are confirmed."""
        diff_ik_ready = (
            self._diff_ik_client is None
            or not self._desired_diff_ik
            or self._diff_ik_enabled
        )
        shaping_ready = (
            self._velocity_shaping_client is None or self._velocity_shaping_enabled
        )
        return (
            diff_ik_ready
            and shaping_ready
            and self._diff_ik_feedback_received
            and self._velocity_shaping_feedback_received
        )

    def _reset_activation_session_locked(self) -> None:
        """Forget recovery budget, blocks and cached states for a new session."""
        self._recovery_attempted = False
        self._recovery_completed = False
        self._controllers_verified_active = False
        self._activation_blocked = False
        self._activation_block_reason = ""
        self._runtime_recovery_required = False
        self._states = None
        self._last_state_update = 0.0

    def _release_diff_ik_locked(self) -> None:
        """Give up Diff-IK ownership now, or once its disable is confirmed."""
        if self._diff_ik_feedback_received and not self._diff_ik_enabled:
            self._diff_ik_owned = False
            self._release_diff_ik_after_disable = False
        else:
            self._diff_ik_owned = True
            self._release_diff_ik_after_disable = True

    def _block_activation_locked(self, reason: str) -> None:
        """Latch an activation block that only a new prepare request clears."""
        self._activation_blocked = True
        self._activation_block_reason = reason

    # Controller states and switching.

    def _request_controller_states(self) -> None:
        """Request current controller lifecycle states without blocking."""
        if not self._list_client.service_is_ready():
            self._warn_service_unavailable("list_controllers")
            return

        with self._lock:
            if self._operation_kind is not None:
                return
            self._operation_kind = "list"
            self._operation_started = time.monotonic()

        try:
            future = self._list_client.call_async(ListControllers.Request())
            future.add_done_callback(self._controller_states_done)
        except Exception as exc:
            with self._lock:
                self._operation_kind = None
                self._next_retry = time.monotonic() + self._retry_backoff_s
            self._warn(f"Failed to call list_controllers: {exc}")

    def _controller_states_done(self, future) -> None:
        """Cache controller states and continue toward the current target."""
        try:
            response = future.result()
            states = {controller.name: controller.state for controller in response.controller}
        except Exception as exc:
            with self._lock:
                self._operation_kind = None
                self._states = None
                self._next_retry = time.monotonic() + self._retry_backoff_s
            self._warn(f"Failed to read controller states: {exc}")
            return

        with self._lock:
            self._states = states
            self._last_state_update = time.monotonic()
            self._operation_kind = None
            self._startup_probe_pending = False
            status_key = (
                tuple(sorted(states.items())),
                bool(self._diff_ik_enabled),
                bool(self._velocity_shaping_enabled),
            )
            controller_loss = self._track_controller_loss_locked(states)

        self._log_controller_states(status_key)
        if controller_loss == "lost":
            self._node.get_logger().warning(
                'Motion controller lost during an active session; '
                'checking hardware before reactivation'
            )
        elif controller_loss == "unrecoverable":
            self._node.get_logger().error(
                'Motion controller lost again after recovery; '
                'activation is blocked until a new prepare request'
            )
        self.poll()

    def _track_controller_loss_locked(self, states: dict[str, str]) -> str:
        """Maintain the verified-active baseline and classify a runtime loss.

        Returns ``"lost"`` for a first loss (hardware is checked before
        reactivation), ``"unrecoverable"`` for a loss after recovery (activation
        is blocked) and ``""`` otherwise.
        """
        controllers_active = bool(self._controllers) and all(
            states.get(name) == 'active' for name in self._controllers
        )
        session_healthy = (
            self._desired_active
            and not self._runtime_recovery_required
            and not self._activation_blocked
        )
        # External IK feedback and an idle-ready startup request are not
        # evidence that our controllers were ever active. Consume the
        # verified baseline once per loss, then allow reconvergence.
        if not (session_healthy and self._controllers_verified_active and not controllers_active):
            if session_healthy and controllers_active:
                self._controllers_verified_active = True
            return ""
        self._controllers_verified_active = False
        self._active_since = 0.0
        # A replacement controller starts stopped, even if its old
        # instance's last armed feedback is still cached here.
        self._reset_enable_request_locked(self._VELOCITY_SHAPING)
        self._drop_enable_state_locked(self._VELOCITY_SHAPING)
        if self._recovery_attempted:
            self._block_activation_locked('controller lost after recovery; prepare required')
            return "unrecoverable"
        self._runtime_recovery_required = True
        return "lost"

    def _log_controller_states(self, status_key: tuple) -> None:
        """Log controller and provider states whenever they change."""
        if status_key == self._last_logged_status:
            return
        self._last_logged_status = status_key
        states, diff_ik_enabled, velocity_shaping_enabled = status_key
        self._node.get_logger().info(
            "Controller manager %s states: %s, diff_ik=%s, velocity_shaping=%s"
            % (
                self._manager_name,
                ", ".join(f"{name}={state}" for name, state in states),
                "enabled" if diff_ik_enabled else "disabled",
                "enabled" if velocity_shaping_enabled else "disabled",
            )
        )

    def _request_switch(self, activate: list[str], deactivate: list[str]) -> None:
        """Request one strict, bounded controller switch operation."""
        if not self._switch_client.service_is_ready():
            self._warn_service_unavailable("switch_controller")
            return

        request = SwitchController.Request()
        request.activate_controllers = activate
        request.deactivate_controllers = deactivate
        request.strictness = SwitchController.Request.STRICT
        request.activate_asap = True
        request.timeout = Duration(seconds=self._switch_timeout_s).to_msg()

        with self._lock:
            if self._operation_kind is not None:
                return
            self._operation_kind = "switch_activate" if activate else "switch_deactivate"
            self._operation_started = time.monotonic()

        self._node.get_logger().info(
            "Requesting controller switch: activate=[%s] deactivate=[%s] "
            "strictness=STRICT activate_asap=True timeout=%.1fs"
            % (
                ", ".join(activate),
                ", ".join(deactivate),
                self._switch_timeout_s,
            )
        )

        try:
            future = self._switch_client.call_async(request)
            future.add_done_callback(self._switch_done)
        except Exception as exc:
            with self._lock:
                self._operation_kind = None
                self._states = None
                self._next_retry = time.monotonic() + self._retry_backoff_s
            self._warn(f"Failed to call switch_controller: {exc}")

    def _switch_done(self, future) -> None:
        """Handle a switch result, then force a state read-back verification."""
        ok = False
        message = ""
        try:
            response = future.result()
            ok = bool(response.ok)
            message = str(getattr(response, "message", ""))
        except Exception as exc:
            message = str(exc)

        with self._lock:
            self._operation_kind = None
            self._states = None
            self._next_retry = time.monotonic() + (
                self._recovery_settle_s if ok else self._retry_backoff_s
            )

        self._node.get_logger().info(
            "Controller switch completed: ok=%s message=%s" % (ok, message or "<none>")
        )

        if not ok:
            self._check_hardware_before_recovery(message)
            return

        # Match the teleop sequence: arm the controller's shaping and IK
        # services immediately after switch success. State refresh remains a
        # later verification step and must not block these enable requests.
        if self._desired_active:
            if self._request_enable_service(
                self._velocity_shaping_client, True, self._VELOCITY_SHAPING
            ):
                return
            if self._desired_diff_ik and self._request_enable_service(
                self._diff_ik_client, True, self._DIFF_IK
            ):
                return

        # Read back lifecycle states when no auxiliary enable service exists.
        with self._lock:
            self._next_retry = 0.0
        self.poll()

    # Hardware check and recovery.

    def _check_hardware_before_recovery(self, switch_message: str = "") -> None:
        """Probe hardware before recovery so healthy hardware is not reset."""
        with self._lock:
            if self._recovery_check_pending:
                return
            self._recovery_check_pending = True
            self._operation_kind = "hardware_probe"
            self._operation_started = time.monotonic()
            self._recovery_failure_message = switch_message
        if not self._hardware_list_client.service_is_ready():
            with self._lock:
                self._recovery_check_pending = False
                self._operation_kind = None
                self._block_activation_locked('hardware state unavailable; prepare required')
            self._warn(
                "Controller activation failed; hardware state unavailable, skipping recovery"
            )
            return
        try:
            future = self._hardware_list_client.call_async(ListHardwareComponents.Request())
            future.add_done_callback(self._hardware_state_done)
        except Exception as exc:
            with self._lock:
                self._recovery_check_pending = False
                self._operation_kind = None
                self._block_activation_locked('hardware probe failed; prepare required')
            self._warn(f"Failed to inspect hardware before recovery: {exc}")

    def _hardware_state_done(self, future) -> None:
        """Recover only when the hardware probe reports a non-active component."""
        try:
            healthy = self._hardware_healthy(future.result())
        except Exception as exc:
            with self._lock:
                self._recovery_check_pending = False
                self._operation_kind = None
                self._block_activation_locked('hardware probe failed; prepare required')
            self._warn(f"Failed to inspect hardware before recovery: {exc}; skipping recovery")
            return
        with self._lock:
            self._recovery_check_pending = False
            self._operation_kind = None
            switch_message = self._recovery_failure_message
            should_recover = (
                not healthy
                and self._desired_active
                and self._recovery_client is not None
                and not self._recovery_attempted
            )
            if healthy:
                self._activation_blocked = False
                self._activation_block_reason = ""
                self._runtime_recovery_required = False
                self._next_retry = 0.0
            elif not should_recover:
                self._block_activation_locked(
                    'hardware not active and recovery exhausted or unavailable; prepare required'
                )
        if should_recover:
            self._request_recovery()
        elif healthy:
            detail = f": {switch_message}" if switch_message else ""
            self._warn(
                f"Controller switch failed while hardware is active; recovery skipped{detail}"
            )
            self.poll()
        else:
            self._warn(self._activation_block_reason)

    @staticmethod
    def _hardware_healthy(response) -> bool:
        """Return whether every reported hardware component is active."""
        components = list(response.component)
        return bool(components) and all(
            component.state.label == "active" for component in components
        )

    def _request_recovery(self) -> None:
        """Recover the robot once before retrying a failed activation."""
        if not self._recovery_client.service_is_ready():
            self._warn_service_unavailable("recover_hardware")
            with self._lock:
                self._next_retry = time.monotonic() + self._retry_backoff_s
            return
        with self._lock:
            if self._operation_kind is not None or self._recovery_attempted:
                return
            self._recovery_attempted = True
            self._recovery_completed = False
            self._controllers_verified_active = False
            self._operation_kind = "recover_hardware"
            self._operation_started = time.monotonic()
        try:
            future = self._recovery_client.call_async(Trigger.Request())
        except Exception as exc:
            with self._lock:
                self._operation_kind = None
                self._recovery_attempted = False
                self._next_retry = time.monotonic() + self._retry_backoff_s
            self._warn(f"Failed to call recover_hardware: {exc}")
            return
        # Once dispatched, callback/logging failures must not refund the
        # recovery budget: the hardware may already be processing the request.
        self._node.get_logger().warning(
            "Controller activation failed; hardware recovery request sent"
        )
        future.add_done_callback(self._recovery_done)

    def _recovery_done(self, future) -> None:
        """Handle hardware recovery and retry controller convergence."""
        with self._lock:
            if self._operation_kind != "recover_hardware":
                return
        try:
            response = future.result()
            ok = bool(response.success)
            message = str(getattr(response, "message", ""))
        except Exception as exc:
            ok = False
            message = str(exc)
        with self._lock:
            self._operation_kind = None
            self._states = None
            if ok:
                self._next_retry = 0.0
                self._recovery_completed = True
                self._runtime_recovery_required = False
            else:
                self._next_retry = time.monotonic() + self._retry_backoff_s
                self._block_activation_locked('hardware recovery failed; prepare required')
        if not ok:
            detail = f": {message}" if message else ""
            self._warn(f"Hardware recovery failed{detail}")
            return
        self._node.get_logger().info(
            "Hardware recovery completed; reloading motion controllers")
        self._request_reload_list()

    # Controller reload after hardware recovery.

    def _request_reload_list(self) -> None:
        """List controllers before unloading stale post-fault instances."""
        if not self._list_client.service_is_ready():
            self._warn_service_unavailable("list_controllers")
            with self._lock:
                self._next_retry = time.monotonic() + self._retry_backoff_s
            return
        with self._lock:
            self._operation_kind = "reload_list"
            self._operation_started = time.monotonic()
        try:
            future = self._list_client.call_async(ListControllers.Request())
            future.add_done_callback(self._reload_list_done)
        except Exception as exc:
            with self._lock:
                self._operation_kind = None
                self._next_retry = time.monotonic() + self._retry_backoff_s
            self._warn(f"Failed to list controllers for reload: {exc}")

    def _reload_list_done(self, future) -> None:
        """Select configured motion controllers and begin reloading them."""
        try:
            response = future.result()
            self._reload_states = {
                controller.name: controller.state
                for controller in response.controller
            }
        except Exception as exc:
            with self._lock:
                self._operation_kind = None
                self._next_retry = time.monotonic() + self._retry_backoff_s
            self._warn(f"Failed to read controllers for reload: {exc}")
            return
        with self._lock:
            self._operation_kind = None
            self._reload_queue = [
                name for name in dict.fromkeys(
                    (*self._controllers, *self._conflicting_controllers)
                )
                if name in self._reload_states
                and self._reload_states[name] != "active"
            ]
        self._reload_next()

    def _reload_next(self) -> None:
        """Unload, load, and configure one motion controller at a time."""
        with self._lock:
            if self._operation_kind is not None:
                return
            name = self._pop_reload_candidate_locked()
            if name is None:
                self._states = dict(self._reload_states)
                self._last_state_update = time.monotonic()
                self._next_retry = 0.0
        if name is None:
            self._node.get_logger().info(
                "Motion controllers reloaded; retrying activation")
            self.poll()
            return
        if self._reload_states[name] == "active":
            self._warn(
                f"Cannot reload active controller '{name}' after recovery")
            with self._lock:
                self._block_activation_locked(
                    'cannot reload active controller; prepare required'
                )
            return
        if not self._unload_client.service_is_ready():
            self._warn_service_unavailable("unload_controller")
            with self._lock:
                self._block_activation_locked('unload service unavailable; prepare required')
            return
        with self._lock:
            self._operation_kind = "unload"
            self._operation_started = time.monotonic()
        future = self._unload_client.call_async(UnloadController.Request(name=name))
        future.add_done_callback(lambda completed: self._unload_done(completed, name))

    def _pop_reload_candidate_locked(self) -> Optional[str]:
        """Pop the next queued controller that is still loaded."""
        while self._reload_queue:
            name = self._reload_queue.pop(0)
            if name in self._reload_states:
                return name
        return None

    def _unload_done(self, future, name: str) -> None:
        """Load the controller again after a successful unload."""
        if not self._response_ok(future) or not self._load_client.service_is_ready():
            with self._lock:
                self._operation_kind = None
                self._block_activation_locked(f'failed to reload {name}; prepare required')
            self._warn(f"Failed to reload controller '{name}'")
            return
        with self._lock:
            self._operation_kind = "load"
        future = self._load_client.call_async(LoadController.Request(name=name))
        future.add_done_callback(lambda completed: self._load_done(completed, name))

    def _load_done(self, future, name: str) -> None:
        """Configure a freshly loaded controller before continuing the queue."""
        if not self._response_ok(future) or not self._configure_client.service_is_ready():
            with self._lock:
                self._operation_kind = None
                self._block_activation_locked(f'failed to load {name}; prepare required')
            self._warn(f"Failed to load controller '{name}'")
            return
        with self._lock:
            self._operation_kind = "configure"
        future = self._configure_client.call_async(
            ConfigureController.Request(name=name))
        future.add_done_callback(lambda completed: self._configure_done(completed, name))

    def _configure_done(self, future, name: str) -> None:
        """Finish one controller reload and advance to the next controller."""
        ok = self._response_ok(future)
        with self._lock:
            self._operation_kind = None
            if ok:
                self._reload_states[name] = 'inactive'
            else:
                self._block_activation_locked(f'failed to configure {name}; prepare required')
        if not ok:
            self._warn(f"Failed to configure controller '{name}'")
            return
        self._reload_next()

    @staticmethod
    def _response_ok(future) -> bool:
        """Return a controller-manager response's ``ok`` flag, ``False`` on error."""
        try:
            return bool(future.result().ok)
        except Exception:
            return False

    # Optional SetBool motion providers (Diff-IK and velocity shaping).

    def _request_enable_service(self, client, enabled: bool, description: str) -> bool:
        """Request one optional SetBool transition; return whether one is pending."""
        if client is None:
            return False
        flag, requested, request_deadline = self._enable_request_state(description)
        if flag == enabled:
            return False
        if requested == enabled and time.monotonic() < request_deadline:
            return False
        if not client.service_is_ready():
            self._invalidate_enable_service_state(description)
            self._warn_service_unavailable(description)
            return True
        request = SetBool.Request()
        request.data = enabled
        with self._lock:
            if self._operation_kind is not None or (enabled and self._activation_blocked):
                return True
            self._operation_kind = "enable_" + description
            self._operation_started = time.monotonic()
            self._enable_request_generation += 1
            request_generation = self._enable_request_generation
            self._mark_enable_requested_locked(description, enabled)
        try:
            future = client.call_async(request)
            self._node.get_logger().info(
                f"{description} {'enable' if enabled else 'disable'} request sent"
            )
            future.add_done_callback(
                lambda completed: self._enable_service_done(
                    completed, description, enabled, request_generation
                )
            )
        except Exception as exc:
            with self._lock:
                self._operation_kind = None
                self._next_retry = time.monotonic() + self._retry_backoff_s
            self._warn(f"Failed to call {description} service: {exc}")
        return True

    def _enable_request_state(self, description: str) -> tuple:
        """Return a provider's confirmed state, pending request and its deadline."""
        if description == self._DIFF_IK:
            return (
                self._diff_ik_enabled,
                self._diff_ik_requested,
                self._diff_ik_request_deadline,
            )
        return (
            self._velocity_shaping_enabled,
            self._velocity_shaping_requested,
            self._velocity_shaping_request_deadline,
        )

    def _mark_enable_requested_locked(self, description: str, enabled: bool) -> None:
        deadline = time.monotonic() + self._ENABLE_REQUEST_TIMEOUT_S
        if description == self._DIFF_IK:
            self._diff_ik_requested = enabled
            self._diff_ik_request_deadline = deadline
        else:
            self._velocity_shaping_requested = enabled
            self._velocity_shaping_request_deadline = deadline

    def _reset_enable_request_locked(self, description: str) -> None:
        """Forget a provider's pending request."""
        if description == self._DIFF_IK:
            self._diff_ik_requested = None
            self._diff_ik_request_deadline = 0.0
        else:
            self._velocity_shaping_requested = None
            self._velocity_shaping_request_deadline = 0.0

    def _drop_enable_state_locked(self, description: str) -> None:
        """Mark a provider disabled until its feedback (if required) confirms it."""
        if description == self._DIFF_IK:
            self._diff_ik_enabled = False
            self._diff_ik_feedback_received = not self._diff_ik_feedback_required
        else:
            self._velocity_shaping_enabled = False
            self._velocity_shaping_feedback_received = (
                not self._velocity_shaping_feedback_required
            )

    def _invalidate_enable_service_state(self, description: str) -> None:
        """Forget a cached service-owned state after its server disappears."""
        with self._lock:
            self._reset_enable_request_locked(description)
            if description == self._DIFF_IK:
                self._diff_ik_enabled = False
                if self._diff_ik_feedback_required:
                    self._diff_ik_feedback_received = False
            else:
                self._velocity_shaping_enabled = False
                if self._velocity_shaping_feedback_required:
                    self._velocity_shaping_feedback_received = False

    def _enable_service_done(
        self,
        future,
        description: str,
        enabled: bool,
        request_generation: Optional[int] = None,
    ) -> None:
        """Record an optional SetBool result and continue lifecycle convergence."""
        if request_generation is not None:
            with self._lock:
                if request_generation != self._enable_request_generation:
                    self._warn(
                        f"Ignoring late {description} enable response after timeout"
                    )
                    return
        ok, message = self._enable_result(future, enabled)
        with self._lock:
            self._operation_kind = None
            if ok:
                self._record_enable_accepted_locked(description, enabled)
            else:
                self._drop_enable_state_locked(description)
                self._reset_enable_request_locked(description)
                # Auxiliary enable failure (e.g. shaping still stopping) must
                # not erase a hardware recovery attempt or a safety block.
                self._next_retry = time.monotonic() + self._retry_backoff_s
        self._log_enable_result(description, enabled, ok, message)
        # Shaping is armed first; arm Diff-IK right after it is accepted.
        if (
            ok
            and enabled
            and description == self._VELOCITY_SHAPING
            and self._desired_active
            and self._desired_diff_ik
            and self._request_enable_service(self._diff_ik_client, True, self._DIFF_IK)
        ):
            return
        self.poll()

    @staticmethod
    def _enable_result(future, enabled: bool) -> tuple[bool, str]:
        """Return a SetBool outcome; disabling an inactive provider succeeds."""
        try:
            response = future.result()
            ok = bool(response.success)
            message = str(getattr(response, "message", ""))
            if not enabled and not ok and "not active" in message.lower():
                ok = True
        except Exception as exc:
            ok = False
            message = str(exc)
        return ok, message

    def _log_enable_result(
        self, description: str, enabled: bool, ok: bool, message: str
    ) -> None:
        if not ok:
            detail = f": {message}" if message else ""
            self._warn(f"Failed to change {description} state{detail}")
            return
        self._node.get_logger().info(
            f"{description} {'enable' if enabled else 'disable'} accepted"
            + (f": {message}" if message else "")
        )

    def _record_enable_accepted_locked(self, description: str, enabled: bool) -> None:
        """Trust an accepted request only for providers without state feedback."""
        if description == self._DIFF_IK and not self._diff_ik_feedback_required:
            self._diff_ik_enabled = enabled
            if not enabled and self._release_diff_ik_after_disable:
                self._diff_ik_owned = False
                self._release_diff_ik_after_disable = False
        elif (
            description == self._VELOCITY_SHAPING
            and not self._velocity_shaping_feedback_required
        ):
            self._velocity_shaping_enabled = enabled

    # Diagnostics.

    def _report_inactive_feedback(self, component: str, was_enabled: bool) -> None:
        """Explain unready feedback without claiming a service was dispatched."""
        now = time.monotonic()
        with self._lock:
            last_warning = self._feedback_warning_times.get(component, float('-inf'))
            if not was_enabled and now - last_warning < 2.0:
                return
            self._feedback_warning_times[component] = now
        transition = 'became inactive' if was_enabled else 'remains inactive'
        self._node.get_logger().warning(
            f'{component} {transition}; {self.status()}'
        )

    def _warn_service_unavailable(self, service: str) -> None:
        """Throttle controller-manager discovery warnings."""
        now = time.monotonic()
        if now - self._last_service_warning < 2.0:
            return
        self._last_service_warning = now
        self._warn(f"Waiting for controller_manager/{service} service")

    def _warn(self, message: str) -> None:
        """Log controller warnings without flooding repeated failures."""
        now = time.monotonic()
        if message == self._last_warning_message and now - self._last_warning_time < 2.0:
            return
        self._last_warning_message = message
        self._last_warning_time = now
        self._node.get_logger().warning(message)
