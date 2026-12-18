# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Optional PEG velocity filter between the policy joint velocity and the leader target."""

from __future__ import annotations

import time

import numpy as np
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import SetBool

from fr3_vla.pi05.service_calls import wait_for_future
from fr3_vla.qdot_filter import FilteredQdotIntegrator


class PegFilterMixin:
    """PEG interfaces of the runtime node.

    With ``peg_filter_enabled`` (joint_velocity actions only) the scaled policy qdot is
    sent to the PEG IK, whose filtered qdot is latched here and integrated by the leader
    publish timer. The measured arm state is relayed to PEG with its joint-name prefix.
    Uses the host's ``_lock``, ``_n``, ``_action_mode`` and ``_publish_rate``.
    """

    def _init_peg(self, cfg: dict) -> None:
        self._peg_filter_active = bool(cfg.get("peg_filter_enabled", False)) and (
            self._action_mode == "joint_velocity"
        )
        self._homing_bypass_peg = bool(cfg.get("homing_bypass_peg", False))
        self._peg_velocity_timeout_s = float(cfg.get("peg_velocity_timeout_s", 0.05))
        self._peg_raw_qdot_norm = 0.0
        self._peg_filtered_qdot_norm = 0.0
        self._peg_integrator: FilteredQdotIntegrator | None = None
        self._peg_velocity_pub = None
        self._peg_joint_state_pub = None
        self._peg_enable_client = None
        if not self._peg_filter_active:
            return
        self._peg_joint_prefix = str(cfg["peg_joint_name_prefix"])
        self._peg_integrator = FilteredQdotIntegrator(
            timeout_s=self._peg_velocity_timeout_s,
            max_dt=2.0 / self._publish_rate,
        )
        self._peg_velocity_pub = self.create_publisher(
            Float64MultiArray, str(cfg["peg_velocity_input_topic"]), 1,
        )
        self.create_subscription(
            Float64MultiArray,
            str(cfg["peg_velocity_output_topic"]),
            self._on_peg_filtered_velocity,
            1,
        )
        self._peg_joint_state_pub = self.create_publisher(
            JointState, str(cfg["peg_joint_state_topic"]), 1,
        )
        self._peg_enable_client = self.create_client(SetBool, str(cfg["peg_enable_service"]))

    def _relay_arm_state_to_peg(self, msg: JointState) -> None:
        if self._peg_joint_state_pub is None:
            return
        relayed = JointState()
        relayed.header = msg.header
        relayed.name = [
            name if name.startswith(self._peg_joint_prefix) else self._peg_joint_prefix + name
            for name in msg.name
        ]
        relayed.position = list(msg.position)
        relayed.velocity = list(msg.velocity)
        relayed.effort = list(msg.effort)
        self._peg_joint_state_pub.publish(relayed)

    def _on_peg_filtered_velocity(self, msg: Float64MultiArray) -> None:
        values = np.asarray(msg.data, dtype=np.float64).reshape(-1)
        if values.shape != (self._n,) or not np.isfinite(values).all():
            self.get_logger().warning("Ignored malformed PEG filtered joint velocity")
            return
        with self._lock:
            self._peg_integrator.latch(values, now=time.monotonic())
            self._peg_filtered_qdot_norm = float(np.linalg.norm(values))

    def _set_peg_enabled(self, flag: bool, timeout_s: float = 3.0) -> bool:
        if not self._peg_filter_active:
            return True
        client = self._peg_enable_client
        if not client.wait_for_service(timeout_sec=timeout_s):
            self.get_logger().error("PEG enable service is unavailable")
            return False
        future = client.call_async(SetBool.Request(data=flag))
        if not wait_for_future(future, timeout_s, 0.01):
            action = "enabling" if flag else "disabling"
            self.get_logger().error(f"Timed out {action} PEG")
            return False
        response = future.result()
        if response is None or not response.success:
            message = "no response" if response is None else response.message
            self.get_logger().error(f"Failed to set PEG enabled={flag}: {message}")
            return False
        self.get_logger().info(
            "PEG enabled for inference" if flag else "PEG disabled for direct homing"
        )
        return True

    def ensure_peg_enabled(self, timeout_s: float = 3.0) -> bool:
        return self._set_peg_enabled(True, timeout_s)

    def peg_filter_status(self) -> str:
        if self._peg_integrator is None:
            return "disabled"
        with self._lock:
            age = self._peg_integrator.age(now=time.monotonic())
            raw_norm = self._peg_raw_qdot_norm
            filtered_norm = self._peg_filtered_qdot_norm
        if age is None:
            return "waiting"
        state = "fresh" if age <= self._peg_velocity_timeout_s else "stale"
        return f"{state} {age * 1000:.0f} ms |qdot| {raw_norm:.3f}->{filtered_norm:.3f}"
