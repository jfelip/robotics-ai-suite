# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Cursor rays, drag planes and link-frame transforms of the viewer."""

from typing import Optional, Sequence, Tuple

import numpy as np

from psv_core.render_backends.utils import pose_to_matrix


def cursor_ray(gl_model: np.ndarray, fovy: float, x: float, y: float,
               width: float, height: float) -> Tuple[np.ndarray, np.ndarray]:
    """World ray through a window pixel.

    Args:
        gl_model: Camera-to-world transform, OpenGL convention (x right, y up, z back).
        fovy: Vertical field of view [rad].
        x: Pixel column, 0 at the left edge.
        y: Pixel row, 0 at the top edge.
        width: Window width in pixels.
        height: Window height in pixels.

    Returns:
        (origin, unit direction) in the world frame.
    """
    tan_half = np.tan(fovy / 2.0)
    aspect = width / height if height > 0 else 1.0
    direction_cam = np.array([(2.0 * x / width - 1.0) * tan_half * aspect,
                              (1.0 - 2.0 * y / height) * tan_half,
                              -1.0])
    direction = gl_model[:3, :3] @ direction_cam
    return gl_model[:3, 3].copy(), direction / np.linalg.norm(direction)


def intersect_plane(origin: np.ndarray, direction: np.ndarray, plane_point: np.ndarray,
                    plane_normal: np.ndarray) -> Optional[np.ndarray]:
    """Point where a ray meets a plane, or None when it is parallel or behind the origin."""
    denom = float(np.dot(direction, plane_normal))
    if abs(denom) < 1e-9:
        return None
    t = float(np.dot(plane_point - origin, plane_normal)) / denom
    if t < 0.0:
        return None
    return origin + t * direction


def world_to_link(point: Sequence[float], link_pos: Sequence[float],
                  link_quat_xyzw: Sequence[float]) -> np.ndarray:
    """Transform a world point into a link frame."""
    pose = pose_to_matrix(tuple(link_pos), tuple(link_quat_xyzw))
    return pose[:3, :3].T @ (np.asarray(point, dtype=float) - pose[:3, 3])


def link_to_world(point: Sequence[float], link_pos: Sequence[float],
                  link_quat_xyzw: Sequence[float]) -> np.ndarray:
    """Transform a link-frame point into the world frame."""
    pose = pose_to_matrix(tuple(link_pos), tuple(link_quat_xyzw))
    return pose[:3, :3] @ np.asarray(point, dtype=float) + pose[:3, 3]
