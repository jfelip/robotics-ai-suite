# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Integration of the policy actions into the leader target of the impedance controller."""

from __future__ import annotations

import time

import numpy as np
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


class LeaderTargetMixin:
    """Leader joint target followed by ``franka_fr3_arm_controllers/JointImpedanceController``.

    Policy actions are integrated into the target (``joint_velocity``) or slew-limited
    towards a setpoint (``joint_position``). A timer republishes the target at
    ``publish_rate``, decoupled from the policy tick: the impedance controller faults if
    the leader target is stale for more than 0.5 s, e.g. during model warmup or
    action-queue holds. Uses the host's ``_lock``, ``_n``, ``_arm_joints``, ``_arm_q``,
    ``_dry_run``, ``_motion_cancel``, the gripper and the PEG mixins.
    """

    def _init_leader(self, cfg: dict) -> None:
        self._speed_scale = float(cfg.get("speed_scale", 0.8))
        self._dt = 1.0 / float(cfg["fps"])
        self._action_mode = str(cfg.get("action_mode", "joint_velocity"))
        self._position_encoding = str(cfg.get("position_encoding", "delta"))
        # Per-tick slew cap of joint_position actions: qdot_max as a position step.
        self._step_max = float(cfg["qdot_max"]) * self._dt
        self._pos_min = np.asarray(cfg["position_min"], dtype=np.float64)
        self._pos_max = np.asarray(cfg["position_max"], dtype=np.float64)
        self._publish_rate = float(cfg["publish_rate"])
        self._q_leader: np.ndarray | None = None
        self._grip_cmd = 0.0
        self._publishing = False
        self._leader_pub = self.create_publisher(JointState, str(cfg["leader_topic"]), 10)

    def _start_leader_timer(self) -> None:
        self.create_timer(1.0 / self._publish_rate, self._publish_leader)

    def _publish_leader(self) -> None:
        with self._lock:
            self._check_gripper_stop_locked()
            if not self._dry_run:
                self._poll_gripper_locked()
            if self._q_leader is None or not self._publishing or self._dry_run:
                return
            if self._peg_integrator is not None:
                self._q_leader = self._peg_integrator.integrate(
                    self._q_leader,
                    self._pos_min,
                    self._pos_max,
                    now=time.monotonic(),
                )
            q = self._q_leader.copy()
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = self._arm_joints
        js.position = q.tolist()
        self._leader_pub.publish(js)

    def seed(self) -> None:
        """Seed the leader target at the current FR3 pose (no jump on engage)."""
        with self._lock:
            if self._arm_q is None:
                raise RuntimeError("Cannot seed: no arm joint state received yet")
            self._q_leader = self._arm_q.copy()
            self._grip_cmd = self._grip_norm
            if self._peg_integrator is not None:
                self._peg_integrator.reset_clock()

    def set_publishing(self, flag: bool) -> None:
        with self._lock:
            self._publishing = flag
            if not flag and self._gripper.release() is not None and not self._dry_run:
                self._request_gripper_stop_locked()

    def is_publishing(self) -> bool:
        with self._lock:
            return self._publishing

    def send_action(self, action: np.ndarray) -> None:
        """Apply one policy action ``[arm(7), gripper]`` to the leader and gripper targets."""
        action = np.asarray(action, dtype=np.float64).reshape(-1)[: self._n + 1]
        if action.shape != (self._n + 1,) or not np.isfinite(action).all():
            raise ValueError(f"Expected {self._n + 1} finite policy action values")
        if self._dry_run:
            return
        arm = action[: self._n]
        grip = float(np.clip(action[self._n], 0.0, 1.0))
        peg_message = None
        with self._lock:
            if self._motion_cancel.is_set():
                raise RuntimeError("Policy action rejected: stop requested")
            self._gripper.set_target(grip, time.monotonic())
            if self._q_leader is None:
                return
            if self._peg_filter_active:
                scaled = arm * self._speed_scale
                peg_message = Float64MultiArray(data=scaled.tolist())
                self._peg_raw_qdot_norm = float(np.linalg.norm(scaled))
            else:
                self._q_leader = self._next_leader_target_locked(arm)
            self._grip_cmd = grip
        if peg_message is not None:
            self._peg_velocity_pub.publish(peg_message)

    def _next_leader_target_locked(self, arm: np.ndarray) -> np.ndarray:
        if self._action_mode == "joint_position":
            if self._position_encoding == "delta":
                base = self._arm_q if self._arm_q is not None else self._q_leader
                target = base + arm
            else:
                target = arm
            step = np.clip(target - self._q_leader, -self._step_max, self._step_max)
        else:
            step = arm * self._dt
        return np.clip(self._q_leader + step * self._speed_scale, self._pos_min, self._pos_max)

    @property
    def action_mode_display(self) -> str:
        if self._action_mode == "joint_position":
            return f"joint_position ({self._position_encoding})"
        return self._action_mode

    @property
    def speed_scale(self) -> float:
        return self._speed_scale

    def adjust_speed(self, delta: float) -> float:
        """Nudge the velocity gain (clamped 0.05..1.5); applies to the next tick."""
        self._speed_scale = float(min(1.5, max(0.05, round(self._speed_scale + delta, 2))))
        return self._speed_scale
