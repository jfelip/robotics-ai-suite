# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Dependency-light rigid-transform operations for catalog poses."""

from math import acos, sqrt

import numpy as np

from object_manipulation_primitives.catalog.models import Pose, Vector3


def pose_matrix(pose: Pose) -> np.ndarray:
    """Convert a catalog pose to a homogeneous transform matrix."""
    x, y, z, w = pose.orientation_xyzw
    rotation = np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
    ])
    transform = np.eye(4)
    transform[:3, :3] = rotation
    transform[:3, 3] = pose.position
    return transform


def matrix_pose(transform: np.ndarray) -> Pose:
    """Convert a homogeneous transform to a normalized catalog pose."""
    rotation = transform[:3, :3]
    trace = float(np.trace(rotation))
    if trace > 0.0:
        scale = sqrt(trace + 1.0) * 2.0
        quaternion = (
            (rotation[2, 1] - rotation[1, 2]) / scale,
            (rotation[0, 2] - rotation[2, 0]) / scale,
            (rotation[1, 0] - rotation[0, 1]) / scale,
            0.25 * scale,
        )
    else:
        index = int(np.argmax(np.diag(rotation)))
        next_index = (index + 1) % 3
        last_index = (index + 2) % 3
        scale = sqrt(
            1.0 + rotation[index, index]
            - rotation[next_index, next_index]
            - rotation[last_index, last_index]
        ) * 2.0
        values = [0.0, 0.0, 0.0, 0.0]
        values[index] = 0.25 * scale
        values[3] = (
            rotation[last_index, next_index]
            - rotation[next_index, last_index]
        ) / scale
        values[next_index] = (
            rotation[next_index, index] + rotation[index, next_index]
        ) / scale
        values[last_index] = (
            rotation[last_index, index] + rotation[index, last_index]
        ) / scale
        quaternion = tuple(values)
    norm = sqrt(sum(value * value for value in quaternion))
    normalized = tuple(value / norm for value in quaternion)
    return Pose(
        position=tuple(float(value) for value in transform[:3, 3]),
        orientation_xyzw=normalized,
    )


def compose(parent: Pose, child: Pose) -> Pose:
    """Compose a parent-frame pose with a child-frame pose."""
    return matrix_pose(pose_matrix(parent) @ pose_matrix(child))


def pose_distance(
    first: Pose,
    second: Pose,
    *,
    translation_weight: float = 1.0,
    rotation_weight: float = 1.0,
) -> float:
    """Return a weighted translation and rotation pose distance."""
    if translation_weight < 0.0 or rotation_weight < 0.0:
        raise ValueError('pose distance weights must be non-negative')
    translation = sqrt(sum(
        (actual - target) ** 2
        for actual, target in zip(first.position, second.position, strict=True)
    ))
    first_norm = sqrt(sum(value * value for value in first.orientation_xyzw))
    second_norm = sqrt(sum(value * value for value in second.orientation_xyzw))
    if first_norm == 0.0 or second_norm == 0.0:
        raise ValueError('pose orientations must have non-zero norms')
    quaternion_dot = abs(sum(
        actual * target / (first_norm * second_norm)
        for actual, target in zip(first.orientation_xyzw, second.orientation_xyzw, strict=True)
    ))
    rotation = 2.0 * acos(min(1.0, quaternion_dot))
    return translation_weight * translation + rotation_weight * rotation


def translated(pose: Pose, vector: Vector3, distance_m: float) -> Pose:
    """Translate a pose by a reference-frame unit vector and distance."""
    position = tuple(
        value + direction * distance_m
        for value, direction in zip(pose.position, vector, strict=True)
    )
    return Pose(position=position, orientation_xyzw=pose.orientation_xyzw)


def pregrasp_pose(grasp_pose: Pose, approach_vector: Vector3, distance_m: float) -> Pose:
    """Return the pose before grasping along the opposite approach direction."""
    return translated(
        grasp_pose,
        tuple(-value for value in approach_vector),
        distance_m,
    )
