# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Tuple

import numpy as np


@dataclass(frozen=True)
class HolonomicWrenchConfig:
    # Command interpretation
    command_frame: str = "base"  # "base" or "world" (planar)

    # Control gains (simple P on velocity error)
    kp_lin: float = 8.0  # [1/s]
    kp_ang: float = 6.0  # [1/s]

    # Optional additional damping on current velocity (helps stability)
    kd_lin: float = 0.0  # [N/(m/s)] if mass is known this is extra
    kd_ang: float = 0.0  # [Nm/(rad/s)]

    # Physical limits
    mu: float = 0.8
    gravity: float = 9.81
    max_force: Optional[float] = None  # [N] overrides mu*m*g if set
    max_torque: Optional[float] = None  # [Nm]

    # Mass/inertia model
    mass_kg: Optional[float] = None

    # Safety / behavior
    enable: bool = True


class HolonomicWrenchController:
    """Holonomic base controller (option 2): PD on planar base twist -> world wrench.

    This intentionally does NOT simulate wheels/rollers.
    It produces holonomic motion when traction allows, and slips when limits are exceeded.
    """

    def __init__(self, cfg: HolonomicWrenchConfig):
        self.cfg = cfg

    @staticmethod
    def _yaw_from_quat_xyzw(quat_xyzw: np.ndarray) -> float:
        # yaw from quaternion (x, y, z, w)
        x, y, z, w = quat_xyzw
        # standard yaw extraction
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        return float(np.arctan2(siny_cosp, cosy_cosp))

    def compute_wrench_world(
        self,
        desired_twist: np.ndarray,
        base_pose_xyzw: Tuple[np.ndarray, np.ndarray],
        base_vel_world: Tuple[np.ndarray, np.ndarray],
        mass_kg: float,
    ) -> Tuple[np.ndarray, np.ndarray]:
        """Return (force_world[3], torque_world[3]) to apply at base COM."""

        if not self.cfg.enable:
            return np.zeros(3), np.zeros(3)

        desired_twist = np.asarray(desired_twist, dtype=float).reshape(-1)
        if desired_twist.size >= 6:
            vx, vy, wz = float(desired_twist[0]), float(desired_twist[1]), float(desired_twist[5])
        elif desired_twist.size >= 3:
            vx, vy, wz = float(desired_twist[0]), float(desired_twist[1]), float(desired_twist[2])
        else:
            raise ValueError(f"desired_twist must have >=3 elements, got {desired_twist.size}")

        pos_w, quat_xyzw = base_pose_xyzw
        lin_w, ang_w = base_vel_world

        v_des_w = np.array([vx, vy, 0.0], dtype=float)
        w_des_w = np.array([0.0, 0.0, wz], dtype=float)

        if self.cfg.command_frame.lower() == "base":
            yaw = self._yaw_from_quat_xyzw(np.asarray(quat_xyzw, dtype=float))
            cy, sy = float(np.cos(yaw)), float(np.sin(yaw))
            Rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]], dtype=float)
            v_des_w = Rz @ v_des_w
            w_des_w = np.array([0.0, 0.0, wz], dtype=float)
        elif self.cfg.command_frame.lower() == "world":
            pass
        else:
            raise ValueError(f"command_frame must be 'base' or 'world', got {self.cfg.command_frame!r}")

        lin_w = np.asarray(lin_w, dtype=float)
        ang_w = np.asarray(ang_w, dtype=float)

        # Planar velocity error
        e_v = v_des_w[:2] - lin_w[:2]
        e_wz = float(w_des_w[2] - ang_w[2])

        # Force/torque (simple P on velocity error + optional damping)
        force_xy = mass_kg * self.cfg.kp_lin * e_v - self.cfg.kd_lin * lin_w[:2]
        torque_z = mass_kg * self.cfg.kp_ang * e_wz - self.cfg.kd_ang * float(ang_w[2])

        force_w = np.array([force_xy[0], force_xy[1], 0.0], dtype=float)
        torque_w = np.array([0.0, 0.0, torque_z], dtype=float)

        # Traction clamp (planar)
        max_force = self.cfg.max_force
        if max_force is None:
            max_force = float(self.cfg.mu * mass_kg * self.cfg.gravity)

        norm_f = float(np.linalg.norm(force_w[:2]))
        if norm_f > max_force and norm_f > 1e-12:
            force_w[:2] *= (max_force / norm_f)

        if self.cfg.max_torque is not None:
            torque_w[2] = float(np.clip(torque_w[2], -self.cfg.max_torque, self.cfg.max_torque))

        return force_w, torque_w
