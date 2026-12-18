# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Cameras mounted on posed links take their pose from the simulation state."""

import numpy as np
from psv_core.camera_mounts import CameraMounts, fixed_ancestors, parse_joint_tree
from psv_core.collision_geometry import rpy_to_matrix
from psv_core.render_backends.utils import pose_to_matrix
import pytest

# arm (posed) -revolute-> wrist (posed) -fixed-> mount -fixed-> optical
# wrist -revolute-> finger -fixed-> tip (neither posed)
URDF = """<robot name="r">
  <link name="arm"/><link name="wrist"/><link name="mount"/><link name="optical"/>
  <link name="finger"/><link name="tip"/>
  <joint name="j1" type="revolute"><parent link="arm"/><child link="wrist"/>
    <origin xyz="0 0 0.5"/><axis xyz="0 0 1"/></joint>
  <joint name="m" type="fixed"><parent link="wrist"/><child link="mount"/>
    <origin xyz="0.1 0 0" rpy="0 0 1.5707963267948966"/></joint>
  <joint name="o" type="fixed"><parent link="mount"/><child link="optical"/>
    <origin xyz="0 0.02 0" rpy="-1.5707963267948966 0 -1.5707963267948966"/></joint>
  <joint name="j2" type="revolute"><parent link="wrist"/><child link="finger"/>
    <axis xyz="0 0 1"/></joint>
  <joint name="t" type="fixed"><parent link="finger"/><child link="tip"/>
    <origin xyz="0 0 0.05"/></joint>
</robot>
"""


@pytest.fixture
def urdf(tmp_path):
    path = tmp_path / 'r.urdf'
    path.write_text(URDF, encoding='utf-8')
    return str(path)


def transform(xyz, rpy):
    matrix = np.eye(4)
    matrix[:3, 3] = xyz
    matrix[:3, :3] = rpy_to_matrix(rpy)
    return matrix


def test_fixed_ancestors_stop_at_a_moving_joint(urdf):
    tree, links = parse_joint_tree(urdf)
    chain = fixed_ancestors(tree, links, 'optical')
    assert [link for link, _ in chain] == ['optical', 'mount', 'wrist']
    expected = (transform([0.1, 0, 0], [0, 0, np.pi / 2])
                @ transform([0, 0.02, 0], [-np.pi / 2, 0, -np.pi / 2]))
    np.testing.assert_allclose(chain[-1][1], expected, atol=1e-12)
    assert fixed_ancestors(tree, links, 'missing') == []


def test_a_mounted_camera_follows_its_link_pose(urdf):
    mounts = CameraMounts()
    mounts.add_body('robot', urdf, ['arm', 'wrist'], {'wrist_cam': 'optical'})
    assert mounts.links_of('robot') == {'wrist'}
    assert mounts.pose('wrist_cam') is None  # no state yet
    position, orientation = (0.3, -0.2, 0.7), (0.0, 0.0, 0.38268343, 0.92387953)
    mounts.set_link_pose('robot', 'wrist', position, orientation)
    expected = (pose_to_matrix(position, orientation)
                @ transform([0.1, 0, 0], [0, 0, np.pi / 2])
                @ transform([0, 0.02, 0], [-np.pi / 2, 0, -np.pi / 2]))
    np.testing.assert_allclose(mounts.pose('wrist_cam'), expected, atol=1e-9)


def test_cameras_without_a_posed_fixed_ancestor_are_not_mounted(urdf, tmp_path):
    mounts = CameraMounts()
    frames = {'tip_cam': 'tip', 'pole_cam': 'pole_optical'}
    mounts.add_body('robot', urdf, ['arm', 'wrist'], frames)
    mounts.add_body('broken', str(tmp_path / 'missing.urdf'), ['arm'], frames)
    mounts.add_body('mesh', '', ['arm'], frames)
    assert mounts.pose('tip_cam') is None
    assert mounts.pose('pole_cam') is None
    assert mounts.links_of('robot') == set()


def test_a_camera_mounts_on_the_first_body_that_carries_it(urdf, tmp_path):
    mounts = CameraMounts()
    mounts.add_body('robot', urdf, ['arm', 'wrist'], {'cam': 'optical'})
    mounts.add_body('copy', urdf, ['arm', 'wrist', 'optical'], {'cam': 'optical'})
    assert mounts.links_of('robot') == {'wrist'}
    assert mounts.links_of('copy') == set()


def test_a_removed_body_takes_its_cameras_with_it(urdf):
    mounts = CameraMounts()
    mounts.add_body('robot', urdf, ['arm', 'wrist'], {'cam': 'optical'})
    mounts.set_link_pose('robot', 'wrist', (0.0, 0.0, 0.5), (0.0, 0.0, 0.0, 1.0))
    mounts.remove_body('robot')
    assert mounts.links_of('robot') == set()
    assert mounts.pose('cam') is None
    mounts.add_body('robot', urdf, ['arm', 'wrist'], {'cam': 'optical'})
    assert mounts.links_of('robot') == {'wrist'}
