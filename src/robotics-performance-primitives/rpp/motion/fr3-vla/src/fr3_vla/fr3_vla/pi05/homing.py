# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Homing of the arm on the velocity controller."""

from __future__ import annotations

import time

import numpy as np
import rclpy
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import SetBool

from fr3_vla.pi05.service_calls import wait_for_future
from fr3_vla.velocity_homing import move_joints_velocity_pid

_ACTIVATION_ATTEMPTS = 3
_ARM_STATE_MAX_AGE_S = 0.5


class HomingMixin:
    """Drive the arm home with joint velocities and leave it holding on that controller.

    The velocity controller (an RPP VelocityShapingController) also serves as the idle
    hold. Uses the host's ``_lock``, ``_n``, ``_arm_q``, ``_arm_dq``,
    ``_arm_state_monotonic``, ``_motion_cancel``, ``_pos_min`` and the controller
    switching and PEG mixins.
    """

    def _init_homing(self, cfg: dict) -> None:
        homing_cfg = dict(cfg.get("homing", {}) or {})
        self._home_q = np.asarray(
            homing_cfg.get("home_joint_configuration", self._pos_min * 0.0),
            dtype=np.float64,
        )
        self._homing = {
            "desired_time": float(homing_cfg.get("desired_time_s", 3.5)),
            "timeout": float(homing_cfg.get("timeout_s", 20.0)),
            "gain_p": float(homing_cfg.get("gain_p", 2.0)),
            "desired_error": float(homing_cfg.get("desired_error_rad", 0.02)),
            "rate_hz": float(homing_cfg.get("rate_hz", 100.0)),
        }
        self._activation_velocity_tolerance = float(
            homing_cfg.get("activation_velocity_tolerance_rad_s", 0.005)
        )
        self._activation_settle_s = float(homing_cfg.get("activation_settle_s", 0.10))
        self._activation_wait_s = float(homing_cfg.get("activation_wait_s", 3.0))
        max_vel = homing_cfg.get("max_velocity")
        self._homing_max_velocity = (
            np.asarray(max_vel, dtype=np.float64) if max_vel is not None else None
        )
        self._vel_cmd_pub = self.create_publisher(
            Float64MultiArray, str(cfg["velocity_command_topic"]), 1,
        )
        self._vel_enable_client = self.create_client(
            SetBool, str(cfg["velocity_enable_service"]),
        )

    def get_arm_q(self) -> np.ndarray | None:
        with self._lock:
            return None if self._arm_q is None else self._arm_q.copy()

    def home_via_velocity(self) -> bool:
        """Switch to the velocity controller, PID-move to home, leave it holding.

        Leaves the velocity controller active with shaping disarmed (a zero-velocity
        hold) so the arm stays held; the next engage() switches back to impedance.
        """
        if self._motion_cancel.is_set():
            return False
        if self._home_q.shape != (self._n,):
            self.get_logger().error("home_joint_configuration size mismatch")
            return False
        if not self._prepare_peg_for_homing():
            return False
        if not self._activate_velocity_controller():
            return False
        if self._motion_cancel.is_set():
            return False
        if not self._set_velocity_enabled(True):
            return False
        ok = move_joints_velocity_pid(
            self._publish_homing_velocity,
            self.get_arm_q,
            self._home_q,
            max_velocity=self._homing_max_velocity,
            should_continue=lambda: rclpy.ok() and not self._motion_cancel.is_set(),
            **self._homing,
        )
        self._set_velocity_enabled(False)
        return ok

    def _prepare_peg_for_homing(self) -> bool:
        if not self._homing_bypass_peg:
            return self.ensure_peg_enabled()
        if not self._set_peg_enabled(False):
            return False
        self.get_logger().info("Homing uses direct velocity-controller commands; PEG bypassed")
        return True

    def _activate_velocity_controller(self) -> bool:
        # The velocity controller's own activation guard can still reject the switch on
        # a residual velocity blip from the torque-free gap between deactivating the
        # impedance controller and activating this one; retry the settle+switch rather
        # than failing homing on a single transient rejection.
        for attempt in range(_ACTIVATION_ATTEMPTS):
            if not self._wait_for_arm_still():
                return False
            if self._switch_controllers(self._velocity_controller, self._teleop_controller):
                return True
            self.get_logger().warning(
                "Velocity controller activation rejected, retrying "
                f"(attempt {attempt + 1}/{_ACTIVATION_ATTEMPTS})"
            )
        return False

    def _fresh_arm_max_velocity(self) -> float | None:
        """Largest measured joint speed, or None without a fresh, finite measurement."""
        with self._lock:
            dq = None if self._arm_dq is None else self._arm_dq.copy()
            state_age = time.monotonic() - self._arm_state_monotonic
        if dq is None or state_age > _ARM_STATE_MAX_AGE_S or not np.isfinite(dq).all():
            return None
        return float(np.max(np.abs(dq)))

    def _wait_for_arm_still(self) -> bool:
        """Wait until the arm is still long enough for the velocity controller guard."""
        deadline = time.monotonic() + self._activation_wait_s
        still_since: float | None = None
        last_max_velocity = float("inf")
        while time.monotonic() < deadline:
            if self._motion_cancel.is_set():
                return False
            max_velocity = self._fresh_arm_max_velocity()
            if max_velocity is not None:
                last_max_velocity = max_velocity
            if max_velocity is None or max_velocity > self._activation_velocity_tolerance:
                still_since = None
            elif still_since is None:
                still_since = time.monotonic()
            elif time.monotonic() - still_since >= self._activation_settle_s:
                return True
            time.sleep(0.01)
        self.get_logger().error(
            "Arm did not settle for velocity-controller activation: "
            f"max|dq|={last_max_velocity:.4f} rad/s, "
            f"tolerance={self._activation_velocity_tolerance:.4f}"
        )
        return False

    def _publish_homing_velocity(self, qdot: np.ndarray) -> None:
        message = Float64MultiArray(
            data=np.asarray(qdot, dtype=np.float64).reshape(-1).tolist()
        )
        if not self._homing_bypass_peg and self._peg_filter_active:
            self._peg_velocity_pub.publish(message)
        else:
            self._vel_cmd_pub.publish(message)

    def _set_velocity_enabled(self, flag: bool, timeout_s: float = 3.0) -> bool:
        client = self._vel_enable_client
        if not client.wait_for_service(timeout_sec=timeout_s):
            self.get_logger().error("Velocity controller enable service is unavailable")
            return False
        future = client.call_async(SetBool.Request(data=flag))
        if not wait_for_future(future, timeout_s, 0.01):
            self.get_logger().error("Timed out toggling velocity controller")
            return False
        response = future.result()
        if response is None or not response.success:
            message = "no response" if response is None else response.message
            self.get_logger().error(f"Velocity controller enable({flag}) failed: {message}")
            return False
        return True
