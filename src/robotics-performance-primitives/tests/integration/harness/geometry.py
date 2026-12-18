# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Rigid transforms with xyzw quaternions, as ROS messages carry them."""

from typing import Sequence, Tuple

import numpy as np

Vector = Sequence[float]
Pose = Tuple[np.ndarray, np.ndarray]  # (position xyz, quaternion xyzw)


def quat_normalize(q: Vector) -> np.ndarray:
    """Unit quaternion with a non-negative w, so equal rotations compare equal."""
    q = np.asarray(q, dtype=float)
    q = q / np.linalg.norm(q)
    return -q if q[3] < 0.0 else q


def quat_multiply(a: Vector, b: Vector) -> np.ndarray:
    """Hamilton product a * b of xyzw quaternions."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array([
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ])


def quat_conjugate(q: Vector) -> np.ndarray:
    """Inverse of a unit xyzw quaternion."""
    return np.array([-q[0], -q[1], -q[2], q[3]], dtype=float)


def quat_to_matrix(q: Vector) -> np.ndarray:
    """3x3 rotation matrix of an xyzw quaternion."""
    x, y, z, w = quat_normalize(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def quat_from_rpy(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """xyzw quaternion of fixed-axis roll, pitch and yaw (URDF convention)."""
    cr, sr = np.cos(roll / 2), np.sin(roll / 2)
    cp, sp = np.cos(pitch / 2), np.sin(pitch / 2)
    cy, sy = np.cos(yaw / 2), np.sin(yaw / 2)
    return quat_normalize([
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    ])


def rotation_vector(q: Vector) -> np.ndarray:
    """Axis times angle of an xyzw quaternion, angle in [0, pi]."""
    q = quat_normalize(q)
    sin_half = np.linalg.norm(q[:3])
    if sin_half < 1e-12:
        return np.zeros(3)
    angle = 2.0 * np.arctan2(sin_half, q[3])
    return q[:3] / sin_half * angle


def angle_between(a: Vector, b: Vector) -> float:
    """Rotation angle in radians from orientation a to orientation b."""
    return float(np.linalg.norm(rotation_vector(quat_multiply(quat_conjugate(a), b))))


def compose(a: Pose, b: Pose) -> Pose:
    """Pose a * b: b expressed in the frame of a, then a applied."""
    position = np.asarray(a[0], float) + quat_to_matrix(a[1]) @ np.asarray(b[0], float)
    return position, quat_normalize(quat_multiply(a[1], b[1]))


def inverse(a: Pose) -> Pose:
    """Inverse rigid transform."""
    q = quat_conjugate(quat_normalize(a[1]))
    return -(quat_to_matrix(q) @ np.asarray(a[0], float)), q


def relative(a: Pose, b: Pose) -> Pose:
    """Pose of b expressed in the frame of a."""
    return compose(inverse(a), b)
