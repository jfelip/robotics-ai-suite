# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""UMI gripper mesh geometry expressed relative to ``panda_gripper``."""

from dataclasses import dataclass
from math import cos, pi, sin

from visualization_msgs.msg import Marker

from object_manipulation_primitives.catalog.models import Pose
from object_manipulation_primitives.geometry.transforms import compose

MESH_ROOT = 'package://panda_umi_description/meshes'
BASE_MESH = f'{MESH_ROOT}/panda_gripper_base.obj'
FINGER_MESH = f'{MESH_ROOT}/umi_gripper_finger.obj'


@dataclass(frozen=True)
class UmiMeshPart:
    """One UMI visual mesh and its pose in the grasp control frame."""

    name: str
    resource: str
    pose: Pose


def _quaternion_from_rpy(roll: float, pitch: float, yaw: float):
    half_roll = roll / 2.0
    half_pitch = pitch / 2.0
    half_yaw = yaw / 2.0
    cr, sr = cos(half_roll), sin(half_roll)
    cp, sp = cos(half_pitch), sin(half_pitch)
    cy, sy = cos(half_yaw), sin(half_yaw)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def umi_mesh_parts(
    gripper_width_m: float,
    *,
    base_mesh: str = BASE_MESH,
    finger_mesh: str = FINGER_MESH,
    min_width_m: float = 0.0,
    max_width_m: float = 0.08,
) -> tuple[UmiMeshPart, ...]:
    """Return base and finger meshes at the configured full opening width."""
    if not min_width_m <= gripper_width_m <= max_width_m:
        raise ValueError(
            f'Gripper width {gripper_width_m} m must be in [{min_width_m}, {max_width_m}] m'
        )
    control_to_base = Pose(
        position=(-0.214137, 0.0, 0.0),
        orientation_xyzw=_quaternion_from_rpy(0.0, pi / 2.0, 0.0),
    )
    joint_position = gripper_width_m / 2.0
    left_joint = Pose(
        position=(0.0, -0.016 - joint_position, 0.07),
        orientation_xyzw=_quaternion_from_rpy(0.0, -pi / 2.0, 0.0),
    )
    right_joint = Pose(
        position=(0.0, 0.016 + joint_position, 0.07),
        orientation_xyzw=_quaternion_from_rpy(0.0, pi / 2.0, 0.0),
    )
    right_visual = Pose(
        orientation_xyzw=_quaternion_from_rpy(0.0, 0.0, pi),
    )
    return (
        UmiMeshPart('base', base_mesh, control_to_base),
        UmiMeshPart(
            'left_finger',
            finger_mesh,
            compose(control_to_base, left_joint),
        ),
        UmiMeshPart(
            'right_finger',
            finger_mesh,
            compose(compose(control_to_base, right_joint), right_visual),
        ),
    )


def mesh_marker(
    part: UmiMeshPart,
    pose: Pose | None = None,
    color=None,
) -> Marker:
    """Create an RViz mesh marker for one UMI part."""
    marker = Marker()
    marker.type = Marker.MESH_RESOURCE
    marker.mesh_resource = part.resource
    marker.mesh_use_embedded_materials = False
    marker.scale.x = 1.0
    marker.scale.y = 1.0
    marker.scale.z = 1.0
    marker.color = color or marker.color
    if color is None:
        marker.color.r = 1.0
        marker.color.g = 1.0
        marker.color.b = 1.0
        marker.color.a = 1.0
    marker_pose = pose or part.pose
    marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = (
        marker_pose.position
    )
    (
        marker.pose.orientation.x,
        marker.pose.orientation.y,
        marker.pose.orientation.z,
        marker.pose.orientation.w,
    ) = marker_pose.orientation_xyzw
    return marker
