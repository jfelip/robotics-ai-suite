# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Direct control of the continuous gripper node from the policy gripper targets."""

from __future__ import annotations

import time

import numpy as np
import rclpy
from franka_continuous_gripper_msgs.msg import GripperState
from rclpy.callback_groups import ReentrantCallbackGroup
from std_msgs.msg import Float64
from std_srvs.srv import Trigger

from fr3_vla.gripper_targets import GripperTargetConfig, GripperTargets

# Node of the standalone gripper client; it must not command the gripper concurrently.
STANDALONE_GRIPPER_CLIENT = "franka_gripper_client"
GRIPPER_OPEN_NORM = 1.0
# An explicit open is published for this long, even while idle, so the hand opens before homing.
EXPLICIT_GRIPPER_PUBLISH_S = 5.0


class DirectGripperMixin:
    """Gripper ownership, command output and stop handshake of the runtime node.

    Policy targets go to the position and effort topics of the continuous gripper node;
    releasing ownership calls its stop service, and a handoff is only reported as safe
    once that stop is acknowledged. Uses the host's ``_lock``, ``_dry_run``,
    ``_motion_cancel``, ``_grip_cmd`` and ``_publishing``.
    """

    def _init_gripper(self, cfg: dict) -> None:
        gripper_cfg = dict(cfg["gripper"])
        self._hand_max_width = float(cfg["franka_hand_max_width_m"])
        self._gripper_open_threshold = float(cfg.get("gripper_open_threshold", 0.99))
        self._grip_norm = 0.0
        self._grip_width_m: float | None = None
        self._grip_max_width_m: float | None = None
        self._gripper = GripperTargets(GripperTargetConfig(**gripper_cfg["targets"]))
        self._gripper_paused = False
        self._explicit_gripper_until = 0.0
        self._gripper_stop_future = None
        self._gripper_stop_error = ""
        self._gripper_stop_deadline = 0.0
        self._gripper_stop_timeout = float(gripper_cfg["stop_timeout_s"])
        if not np.isfinite(self._gripper_stop_timeout) or self._gripper_stop_timeout <= 0:
            raise ValueError("gripper.stop_timeout_s must be finite and positive")
        self._gripper_stop_client = self.create_client(
            Trigger, str(gripper_cfg["stop_service"]),
            callback_group=ReentrantCallbackGroup(),
        )
        self.create_subscription(
            GripperState, str(gripper_cfg["state_topic"]), self._on_gripper_state, 10,
        )
        self._gripper_position_pub = self.create_publisher(
            Float64, str(gripper_cfg["position_topic"]), 1,
        )
        self._gripper_effort_pub = self.create_publisher(
            Float64, str(gripper_cfg["effort_topic"]), 1,
        )

    @property
    def gripper_stop_timeout_s(self) -> float:
        return self._gripper_stop_timeout

    def _on_gripper_state(self, msg: GripperState) -> None:
        with self._lock:
            try:
                self._gripper.update_state(msg.position, msg.max_width, time.monotonic())
                self._grip_norm = float(np.clip(msg.position / self._hand_max_width, 0.0, 1.0))
                self._grip_width_m = msg.position
                self._grip_max_width_m = msg.max_width
            except ValueError as error:
                self.get_logger().error(str(error))

    def _request_gripper_stop_locked(self) -> None:
        if self._gripper_stop_future is not None:
            return
        if not self._gripper_stop_client.service_is_ready():
            self._gripper_effort_pub.publish(Float64(data=0.0))
            self._gripper_stop_error = "Gripper stop service unavailable; handoff not confirmed"
            self.get_logger().error(self._gripper_stop_error)
            return
        self._gripper_stop_error = ""
        self._gripper_stop_deadline = time.monotonic() + self._gripper_stop_timeout
        self._gripper_stop_future = self._gripper_stop_client.call_async(Trigger.Request())

    def _check_gripper_stop_locked(self) -> None:
        future = self._gripper_stop_future
        if future is None:
            return
        if future.done():
            self._gripper_stop_error = self._gripper_stop_result(future)
            self._gripper_stop_future = None
            if self._gripper_stop_error:
                self.get_logger().error(self._gripper_stop_error)
        elif time.monotonic() > self._gripper_stop_deadline and not self._gripper_stop_error:
            # Retain the future: a late stop must not race a new activation.
            self._gripper_stop_error = "Gripper stop timed out; handoff not confirmed"
            self.get_logger().error(self._gripper_stop_error)

    def _gripper_stop_result(self, future) -> str:
        """Error text of a completed stop request; empty when it succeeded."""
        try:
            response = future.result()
            if response is None or not response.success:
                message = "no response" if response is None else response.message
                return f"Gripper stop failed: {message}"
        except Exception as error:
            return f"Gripper stop request failed: {error}"
        # A late success keeps an earlier timeout error: the handoff stays unconfirmed.
        return self._gripper_stop_error

    def _poll_gripper_locked(self) -> None:
        """Publish the due gripper command, or stop everything on a gripper fault."""
        command = self._gripper.poll(time.monotonic(), self._gripper_paused)
        if command is None:
            return
        if command.mode == "stop":
            self._publishing = False
            self.get_logger().error(self._gripper.fault)
            self._request_gripper_stop_locked()
        elif not self._publishing and time.monotonic() >= self._explicit_gripper_until:
            # Idle: the gripper belongs to the manipulation coordinator, so nothing is sent.
            return
        elif command.mode == "position":
            self._gripper_position_pub.publish(Float64(data=command.value))
        else:
            self._gripper_effort_pub.publish(Float64(data=command.value))

    def standalone_gripper_client_running(self) -> bool:
        return any(
            name == STANDALONE_GRIPPER_CLIENT
            for name, _ in self.get_node_names_and_namespaces()
        )

    def activate_gripper(self) -> None:
        """Acquire local ownership after mode-level arbitration has completed."""
        if self._dry_run:
            return
        if self.standalone_gripper_client_running():
            raise RuntimeError(
                "Stop the standalone gripper client before using direct Pi0.5 control"
            )
        with self._lock:
            self._check_gripper_stop_locked()
            if self._gripper_stop_future is not None or self._gripper_stop_error:
                raise RuntimeError(self._gripper_stop_error or "Gripper stop still pending")
            self._gripper.activate(time.monotonic())
            self._gripper_paused = False

    def stop_gripper(self) -> bool:
        """Stop owned commands and wait for acknowledgement before handoff."""
        if self._dry_run:
            return True
        with self._lock:
            command = self._gripper.release()
            if command is not None or (
                self._gripper_stop_error and self._gripper_stop_future is None
            ):
                self._request_gripper_stop_locked()
        deadline = time.monotonic() + self._gripper_stop_timeout
        while rclpy.ok():
            with self._lock:
                self._check_gripper_stop_locked()
                if self._gripper_stop_future is None:
                    return not self._gripper_stop_error
            if time.monotonic() >= deadline:
                self.get_logger().error("Gripper stop acknowledgement deadline exceeded")
                return False
            time.sleep(0.01)
        return False

    def gripper_fault(self) -> str:
        with self._lock:
            return self._gripper.fault or self._gripper_stop_error

    def pause_gripper(self, paused: bool) -> None:
        """An explicit pause retains the grasp, but still requires fresh feedback."""
        with self._lock:
            self._gripper_paused = paused
            if not paused and self._gripper.active:
                self._gripper.set_target(self._grip_cmd, time.monotonic())

    def open_gripper(self) -> None:
        if self._dry_run:
            return
        self.activate_gripper()
        with self._lock:
            self._explicit_gripper_until = time.monotonic() + EXPLICIT_GRIPPER_PUBLISH_S
            self._grip_cmd = GRIPPER_OPEN_NORM
            self._gripper.set_target(self._grip_cmd, time.monotonic())

    def gripper_is_open(self) -> bool:
        with self._lock:
            if (not self._gripper.ready(time.monotonic())
                    or self._grip_width_m is None
                    or self._grip_max_width_m is None):
                return False
            return (self._grip_width_m / self._grip_max_width_m) >= self._gripper_open_threshold

    def wait_gripper_open(self, timeout_s: float = 3.0) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if self._motion_cancel.is_set():
                return False
            if self.gripper_is_open():
                return True
            with self._lock:
                if not self._gripper.active:
                    return False
                self._gripper.set_target(GRIPPER_OPEN_NORM, time.monotonic())
            time.sleep(0.05)
        return self.gripper_is_open()

    def gripper_display(self) -> str:
        with self._lock:
            if self._grip_width_m is None:
                return "--"
            return f"{self._grip_width_m:.3f} m ({self._grip_norm:.2f})"
