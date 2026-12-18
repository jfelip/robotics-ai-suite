# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Unit tests for profile-driven end-effector mesh markers."""

from pathlib import Path
import sys

import pytest

pytest.importorskip('visualization_msgs')

_PKG_ROOT = Path(__file__).resolve().parents[1]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

from builtin_interfaces.msg import Time  # noqa: E402
from visualization_msgs.msg import Marker  # noqa: E402

from object_manipulation_primitives.catalog.loader import load_end_effector_profile  # noqa: E402
from object_manipulation_primitives.catalog.models import (  # noqa: E402
    EndEffectorProfile,
    GraspDefinition,
    ObjectDefinition,
    OrientedBoundingBox,
    Pose,
)
from object_manipulation_primitives.visualization.markers import (  # noqa: E402
    MarkerOptions,
    build_object_markers,
)


def _sample_object(profile_id: str, width_m: float = 0.05) -> ObjectDefinition:
    return ObjectDefinition(
        schema_version=1,
        object_id='sample_cube',
        bounding_box=OrientedBoundingBox(center=Pose(), size_m=(0.05, 0.05, 0.05)),
        grasps=(
            GraspDefinition(
                grasp_id='top',
                pose=Pose(),
                end_effector_profile=profile_id,
                gripper_width_m=width_m,
                skills=('pick',),
            ),
        ),
    )


def test_panda_umi_yaml_loads_mesh_uris() -> None:
    profile = load_end_effector_profile(
        _PKG_ROOT / 'config' / 'end_effectors' / 'panda_umi.yaml'
    )
    assert profile.profile_id == 'panda_umi'
    assert profile.base_mesh == 'package://panda_umi_description/meshes/panda_gripper_base.obj'
    assert profile.finger_mesh == 'package://panda_umi_description/meshes/umi_gripper_finger.obj'


def test_custom_end_effector_profile_uses_configured_mesh_uris_and_width_limits() -> None:
    profile = EndEffectorProfile(
        schema_version=1,
        profile_id='custom_gripper',
        min_width_m=0.0,
        max_width_m=0.12,
        default_max_effort_n=10.0,
        base_mesh='package://custom_robot_description/meshes/base.obj',
        finger_mesh='package://custom_robot_description/meshes/finger.obj',
    )
    markers = build_object_markers(
        _sample_object('custom_gripper', width_m=0.10),
        Pose(),
        'world',
        Time(),
        options=MarkerOptions(show_gripper_mesh=True),
        profile='custom_gripper',
        end_effector=profile,
    )
    mesh_uris = [m.mesh_resource for m in markers if m.type == Marker.MESH_RESOURCE]
    assert mesh_uris == [
        'package://custom_robot_description/meshes/base.obj',
        'package://custom_robot_description/meshes/finger.obj',
        'package://custom_robot_description/meshes/finger.obj',
    ]


def test_legacy_panda_umi_profile_without_mesh_fields_keeps_default_meshes() -> None:
    profile = EndEffectorProfile(
        schema_version=1,
        profile_id='panda_umi',
        min_width_m=0.0,
        max_width_m=0.08,
        default_max_effort_n=5.0,
    )
    markers = build_object_markers(
        _sample_object('panda_umi', width_m=0.05),
        Pose(),
        'world',
        Time(),
        options=MarkerOptions(show_gripper_mesh=True),
        profile='panda_umi',
        end_effector=profile,
    )
    mesh_uris = [m.mesh_resource for m in markers if m.type == Marker.MESH_RESOURCE]
    assert mesh_uris == [
        'package://panda_umi_description/meshes/panda_gripper_base.obj',
        'package://panda_umi_description/meshes/umi_gripper_finger.obj',
        'package://panda_umi_description/meshes/umi_gripper_finger.obj',
    ]
