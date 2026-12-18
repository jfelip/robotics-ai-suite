# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Quaternion and rigid-transform helpers (ROS xyzw <-> MuJoCo wxyz)."""

from typing import Sequence, Tuple

import numpy as np

QUAT_EPS = 1e-12


def normalize_quat_xyzw(quat: Sequence[float]) -> np.ndarray:
    """Return a unit quaternion in xyzw order."""
    arr = np.asarray(quat, dtype=float).reshape(4)
    norm = float(np.linalg.norm(arr))
    if not np.isfinite(arr).all() or norm <= QUAT_EPS:
        raise ValueError('Quaternion must be finite and non-zero.')
    return arr / norm


def xyzw_to_wxyz(quat: Sequence[float]) -> np.ndarray:
    """Convert a quaternion from ROS xyzw to MuJoCo wxyz order."""
    arr = normalize_quat_xyzw(quat)
    return np.array([arr[3], arr[0], arr[1], arr[2]], dtype=float)


def wxyz_to_xyzw(quat: Sequence[float]) -> np.ndarray:
    """Convert a quaternion from MuJoCo wxyz to ROS xyzw order."""
    arr = np.asarray(quat, dtype=float).reshape(4)
    norm = float(np.linalg.norm(arr))
    if norm <= QUAT_EPS:
        return np.array([0.0, 0.0, 0.0, 1.0], dtype=float)
    arr = arr / norm
    return np.array([arr[1], arr[2], arr[3], arr[0]], dtype=float)


def rpy_to_quat_xyzw(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Convert URDF XYZ fixed-axis roll-pitch-yaw radians to xyzw."""
    cr, sr = np.cos(0.5 * roll), np.sin(0.5 * roll)
    cp, sp = np.cos(0.5 * pitch), np.sin(0.5 * pitch)
    cy, sy = np.cos(0.5 * yaw), np.sin(0.5 * yaw)
    return np.array([
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    ], dtype=float)


def quat_conjugate_xyzw(quat: Sequence[float]) -> np.ndarray:
    """Return the inverse of a unit xyzw quaternion."""
    arr = normalize_quat_xyzw(quat)
    return np.array([-arr[0], -arr[1], -arr[2], arr[3]], dtype=float)


def quat_multiply_xyzw(q1: Sequence[float], q2: Sequence[float]) -> np.ndarray:
    """Return Hamilton product q1 * q2 in xyzw order."""
    x1, y1, z1, w1 = normalize_quat_xyzw(q1)
    x2, y2, z2, w2 = normalize_quat_xyzw(q2)
    return np.array([
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    ], dtype=float)


def quat_rotate_xyzw(quat: Sequence[float], vec: Sequence[float]) -> np.ndarray:
    """Rotate a 3D vector by a unit xyzw quaternion."""
    x, y, z, w = normalize_quat_xyzw(quat)
    v = np.asarray(vec, dtype=float).reshape(3)
    q_vec = np.array([x, y, z], dtype=float)
    uv = np.cross(q_vec, v)
    uuv = np.cross(q_vec, uv)
    return v + 2.0 * (w * uv + uuv)


def transform_invert(
    pos: Sequence[float], quat_xyzw: Sequence[float]
) -> Tuple[np.ndarray, np.ndarray]:
    """Invert a rigid transform (pos, quat_xyzw)."""
    inv_q = quat_conjugate_xyzw(quat_xyzw)
    inv_p = -quat_rotate_xyzw(inv_q, pos)
    return inv_p, inv_q


def transform_multiply(
    pos1: Sequence[float],
    quat1_xyzw: Sequence[float],
    pos2: Sequence[float],
    quat2_xyzw: Sequence[float],
) -> Tuple[np.ndarray, np.ndarray]:
    """Compose two rigid transforms T1 * T2."""
    p1 = np.asarray(pos1, dtype=float).reshape(3)
    p = p1 + quat_rotate_xyzw(quat1_xyzw, pos2)
    q = quat_multiply_xyzw(quat1_xyzw, quat2_xyzw)
    return p, q
