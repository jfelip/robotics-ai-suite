# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Unit tests for MuJoCo viewer drag hooks (parity with physics_sim_pybullet)."""

from pathlib import Path

import numpy as np
from physics_sim_mujoco.PhysicsSimulationMujoco import PhysicsSimulationMujoco
import pytest

BOX_URDF = """<?xml version="1.0"?>
<robot name="box">
  <link name="box">
    <inertial>
      <origin xyz="0.05 0 0" rpy="0 0 0"/>
      <mass value="2.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
    <collision>
      <geometry><box size="0.2 0.2 0.2"/></geometry>
    </collision>
  </link>
</robot>
"""

CHAIN_URDF = """<?xml version="1.0"?>
<robot name="chain">
  <link name="base">
    <inertial>
      <mass value="10.0"/>
      <inertia ixx="0.1" ixy="0" ixz="0" iyy="0.1" iyz="0" izz="0.1"/>
    </inertial>
  </link>
  <link name="link_a">
    <inertial>
      <origin xyz="0.2 0 0" rpy="0 0 0"/>
      <mass value="3.0"/>
      <inertia ixx="0.02" ixy="0" ixz="0" iyy="0.02" iyz="0" izz="0.02"/>
    </inertial>
  </link>
  <link name="link_b">
    <inertial>
      <origin xyz="0.2 0 0" rpy="0 0 0"/>
      <mass value="1.5"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
  </link>
  <joint name="j1" type="revolute">
    <parent link="base"/>
    <child link="link_a"/>
    <origin xyz="0 0 0.5" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-3.14" upper="3.14" effort="50" velocity="2"/>
  </joint>
  <joint name="j2" type="revolute">
    <parent link="link_a"/>
    <child link="link_b"/>
    <origin xyz="0.4 0 0" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-3.14" upper="3.14" effort="50" velocity="2"/>
  </joint>
</robot>
"""


def _write(tmp_path: Path, name: str, content: str) -> str:
    path = tmp_path / name
    path.write_text(content, encoding='utf-8')
    return str(path)


def test_get_link_pose_returns_link_origin_not_com(tmp_path: Path) -> None:
    """get_link_pose returns the URDF link frame, matching inertial offset."""
    box_urdf = _write(tmp_path, 'box.urdf', BOX_URDF)
    sim = PhysicsSimulationMujoco(timestep=1.0 / 240.0, use_gui=False)
    try:
        sim.set_gravity(0.0, 0.0, 0.0)
        bid = sim.add_body('box', box_urdf, position=(0.0, 0.0, 1.0), fix_base=False)
        sim.build()
        pose = sim.get_link_pose(bid, 'box')
        assert pose is not None
        np.testing.assert_allclose(pose[0], [-0.05, 0.0, 1.0], atol=1e-5)
        np.testing.assert_allclose(pose[1], [0.0, 0.0, 0.0, 1.0], atol=1e-5)
        empty_pose = sim.get_link_pose(bid, '')
        np.testing.assert_allclose(empty_pose[0], pose[0], atol=1e-6)
        np.testing.assert_allclose(empty_pose[1], pose[1], atol=1e-6)
        assert sim.get_link_subtree_mass(bid, '') == pytest.approx(
            sim.get_link_subtree_mass(bid, 'box'), abs=1e-6
        )
        sim.apply_external_force(bid, '', [0.0, 0.0, 10.0], [0.0, 0.0, 1.0])
        sim.step()
        _, _, lin_v, _ = sim.get_mobile_base_pose_and_velocity(bid)
        assert lin_v[2] > 0.01
    finally:
        sim.disconnect()


def test_get_link_subtree_mass_sums_descendants(tmp_path: Path) -> None:
    """Subtree mass equals link mass plus all descendant link masses."""
    chain_urdf = _write(tmp_path, 'chain.urdf', CHAIN_URDF)
    sim = PhysicsSimulationMujoco(timestep=1.0 / 240.0, use_gui=False)
    try:
        cid = sim.add_body('chain', chain_urdf, fix_base=True)
        sim.build()
        assert sim.get_link_subtree_mass(cid, 'base') == pytest.approx(14.5, abs=1e-3)
        assert sim.get_link_subtree_mass(cid, 'link_a') == pytest.approx(4.5, abs=1e-3)
        assert sim.get_link_subtree_mass(cid, 'link_b') == pytest.approx(1.5, abs=1e-3)
        with pytest.raises(ValueError):
            sim.get_link_subtree_mass(cid, 'nonexistent')
        with pytest.raises(ValueError):
            sim.get_link_pose(cid, 'nonexistent')
        with pytest.raises(ValueError):
            sim.apply_external_force(cid, 'nonexistent', [0.0, 0.0, 1.0], [0.0, 0.0, 0.0])
    finally:
        sim.disconnect()


def test_apply_external_force_accelerates_and_clears_after_step(tmp_path: Path) -> None:
    """External force accelerates the body for one step and applies off-COM torque."""
    box_urdf = _write(tmp_path, 'box.urdf', BOX_URDF)
    sim = PhysicsSimulationMujoco(timestep=1.0 / 240.0, use_gui=False)
    try:
        sim.set_gravity(0.0, 0.0, 0.0)
        bid = sim.add_body('box', box_urdf, position=(0.0, 0.0, 1.0), fix_base=False)
        sim.build()

        # Apply upward force offset in Y from COM to induce roll torque too.
        sim.apply_external_force(bid, 'box', [0.0, 0.0, 20.0], [0.0, 0.1, 1.0])
        sim.step()
        _, _, lin_v1, ang_v1 = sim.get_mobile_base_pose_and_velocity(bid)
        assert lin_v1[2] > 0.03
        assert ang_v1[0] > 0.01

        # Next step without applying force must not accelerate further.
        sim.step()
        _, _, lin_v2, _ = sim.get_mobile_base_pose_and_velocity(bid)
        assert lin_v2[2] == pytest.approx(lin_v1[2], abs=1e-4)
    finally:
        sim.disconnect()


def test_pinned_flex_vertex_pose_mass_and_force_rejection() -> None:
    """Pinned flex vertices use flexvert_xpos, report 0 mass, and reject forces."""
    sim = PhysicsSimulationMujoco(timestep=1.0 / 240.0, use_gui=False)
    try:
        cid = sim.add_body(
            'cloth',
            '',
            position=(0.4, -0.2, 0.6),
            fix_base=True,
            options={
                'mujoco_flexcomp': {
                    'name': 'cloth',
                    'type': 'grid',
                    'count': [3, 3, 1],
                    'spacing': [0.05, 0.05, 0.01],
                    'pin_indices': [0, 2],
                    'mass': 0.2,
                },
            },
        )
        sim.build()
        pinned_pos, _ = sim.get_link_pose(cid, 'v_0')
        assert np.linalg.norm(pinned_pos) > 0.3
        assert pinned_pos[2] == pytest.approx(0.6, abs=0.05)
        assert sim.get_link_subtree_mass(cid, 'v_0') == 0.0
        with pytest.raises(ValueError, match='pinned flex vertex'):
            sim.apply_external_force(cid, 'v_0', [0.0, 0.0, 1.0], pinned_pos.tolist())
        # Unpinned vertex remains movable with positive mass.
        assert sim.get_link_subtree_mass(cid, 'v_4') > 0.0
    finally:
        sim.disconnect()
