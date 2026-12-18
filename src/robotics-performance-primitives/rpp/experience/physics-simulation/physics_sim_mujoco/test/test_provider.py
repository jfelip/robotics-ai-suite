# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Unit tests for MuJoCo 4 provider discovery and core contract."""

from pathlib import Path

import numpy as np
from physics_sim_mujoco.PhysicsSimulationMujoco import PhysicsSimulationMujoco
from physics_sim_py.GenericPhysicsSimulation import GenericPhysicsSimulation
from physics_sim_py.provider_loader import load_provider_type, provider_names
import pytest

SIMPLE_BOX_URDF = """<?xml version="1.0"?>
<robot name="simple_box">
  <link name="base_link">
    <inertial>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <mass value="1.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><box size="0.1 0.1 0.1"/></geometry>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><box size="0.1 0.1 0.1"/></geometry>
    </collision>
  </link>
</robot>
"""


def _write_urdf(tmp_path: Path, name: str, content: str) -> str:
    path = tmp_path / name
    path.write_text(content, encoding='utf-8')
    return str(path)


def test_provider_discovery_loads_mujoco() -> None:
    """load_provider_type('mujoco') resolves PhysicsSimulationMujoco."""
    assert 'mujoco' in provider_names()
    provider_cls = load_provider_type('mujoco')
    assert issubclass(provider_cls, GenericPhysicsSimulation)
    assert provider_cls.__name__ == 'PhysicsSimulationMujoco'


def test_ground_plane_and_free_box_drop(tmp_path: Path) -> None:
    """A free box falls under gravity and rests on an empty-URDF ground plane."""
    box_urdf = _write_urdf(tmp_path, 'box.urdf', SIMPLE_BOX_URDF)
    sim = PhysicsSimulationMujoco(timestep=1.0 / 240.0, use_gui=False)
    try:
        ground_id = sim.add_body('ground', '', fix_base=True)
        box_id = sim.add_body('box', box_urdf, position=(0.0, 0.0, 0.3), fix_base=False)

        assert sim.get_body_base_frame(ground_id) == 'ground_plane'
        assert sim.get_body_base_frame(box_id) == 'base_link'
        vis_res, col_res = sim.get_body_marker_resources(box_id)
        assert vis_res is None or isinstance(vis_res, bytes)
        assert col_res is None or isinstance(col_res, bytes)

        sim.build()
        for _ in range(240):
            sim.step()
        sim.update_body_states()

        pose = sim.get_link_pose(box_id, 'base_link')
        assert pose is not None
        assert pose[0][2] == pytest.approx(0.05, abs=0.01)

        links_info = sim.get_links_info(box_id)
        assert len(links_info) == 1
        assert links_info[0]['name'] == 'base_link'
        assert links_info[0]['position'][2] == pytest.approx(0.05, abs=0.01)

        state = sim.body_states[box_id]
        assert len(state) == 1
        assert state[0][2] == pytest.approx(0.05, abs=0.01)
    finally:
        sim.disconnect()


def test_mobile_base_velocity_and_remove_body(tmp_path: Path) -> None:
    """Mobile base velocity hooks move a free body and remove_body cleans up."""
    box_urdf = _write_urdf(tmp_path, 'mobile.urdf', SIMPLE_BOX_URDF)
    sim = PhysicsSimulationMujoco(timestep=1.0 / 240.0, use_gui=False)
    try:
        sim.set_gravity(0.0, 0.0, 0.0)
        box_id = sim.add_body('mobile', box_urdf, position=(0.0, 0.0, 1.0), fix_base=False)
        sim.build()
        sim.set_mobile_base_velocity(box_id, [1.0, 0.0, 0.0], [0.0, 0.0, 0.5])
        for _ in range(24):
            sim.step()
        pos, orn, lin_vel, ang_vel = sim.get_mobile_base_pose_and_velocity(box_id)
        assert pos[0] > 0.08
        assert np.linalg.norm(orn) == pytest.approx(1.0, abs=1e-6)
        assert lin_vel[0] == pytest.approx(1.0, abs=0.05)
        assert ang_vel[2] == pytest.approx(0.5, abs=0.05)

        sim.remove_body(box_id)
        with pytest.raises(ValueError):
            sim.get_link_pose(box_id, 'base_link')
    finally:
        sim.disconnect()


def test_mobile_base_angular_velocity_world_frame_when_tilted(tmp_path: Path) -> None:
    """set/get mobile base angular velocity uses world frame even when tilted."""
    box_urdf = _write_urdf(tmp_path, 'tilted_mobile.urdf', SIMPLE_BOX_URDF)
    sim = PhysicsSimulationMujoco(timestep=1.0 / 240.0, use_gui=False)
    try:
        sim.set_gravity(0.0, 0.0, 0.0)
        # Rotate 90 degrees about world +X (xyzw).
        half = np.pi / 4.0
        tilted_quat = [np.sin(half), 0.0, 0.0, np.cos(half)]
        box_id = sim.add_body(
            'mobile', box_urdf, position=(0.0, 0.0, 1.0), orientation=tilted_quat, fix_base=False
        )
        sim.build()

        # Request rotation about world +Z.
        sim.set_mobile_base_velocity(box_id, [0.0, 0.0, 0.0], [0.0, 0.0, 1.0])
        _, ang_vel = sim.get_body_base_velocity(box_id)
        np.testing.assert_allclose(ang_vel, [0.0, 0.0, 1.0], atol=1e-6)

        # Step 0.2 s and confirm rotation occurred around world +Z (body +X moves toward +Y).
        for _ in range(48):
            sim.step()
        _, orn_after, _, ang_after = sim.get_mobile_base_pose_and_velocity(box_id)
        np.testing.assert_allclose(ang_after, [0.0, 0.0, 1.0], atol=1e-3)

        # Rotate local +X by orn_after; world +Z rotation moves +X into +X/+Y plane (z == 0).
        x, y, z, w = orn_after
        body_x_world = np.array([
            1.0 - 2.0 * (y * y + z * z),
            2.0 * (x * y + w * z),
            2.0 * (x * z - w * y),
        ])
        assert body_x_world[1] > 0.15
        assert abs(body_x_world[2]) < 1e-3
    finally:
        sim.disconnect()


def test_mobile_base_velocity_accounts_for_com_offset(tmp_path: Path) -> None:
    """Base velocity get/set converts cleanly between COM and link-origin frames."""
    offset_urdf = """<?xml version="1.0"?>
<robot name="offset_box">
  <link name="base_link">
    <inertial>
      <origin xyz="0.3 -0.2 0.1" rpy="0 0 0"/>
      <mass value="2.0"/>
      <inertia ixx="0.05" ixy="0" ixz="0" iyy="0.05" iyz="0" izz="0.05"/>
    </inertial>
    <collision><geometry><box size="0.2 0.2 0.2"/></geometry></collision>
  </link>
</robot>
"""
    urdf_path = tmp_path / 'offset_box.urdf'
    urdf_path.write_text(offset_urdf, encoding='utf-8')
    dt = 1.0 / 240.0
    sim = PhysicsSimulationMujoco(timestep=dt, use_gui=False)
    try:
        sim.set_gravity(0.0, 0.0, 0.0)
        # Rotate 90 deg around Z so rotated COM offset differs from local offset.
        half = np.pi / 4.0
        orn = (0.0, 0.0, float(np.sin(half)), float(np.cos(half)))
        bid = sim.add_body(
            'offset_box', str(urdf_path), position=(0.0, 0.0, 1.0),
            orientation=orn, fix_base=False,
        )
        sim.build()

        # Pure rotation around COM must leave COM velocity zero and COM stationary.
        import mujoco

        mj_bid = sim._bodies[bid].root_mj_body_id
        vel6 = np.zeros(6, dtype=float)
        com_before, _ = sim.get_body_base_pose(bid)
        sim.set_mobile_base_velocity(bid, [0.0, 0.0, 0.0], [0.0, 0.0, 2.0])
        lin_v, ang_v = sim.get_body_base_velocity(bid)
        np.testing.assert_allclose(lin_v, [0.0, 0.0, 0.0], atol=1e-6)
        np.testing.assert_allclose(ang_v, [0.0, 0.0, 2.0], atol=1e-6)
        mujoco.mj_forward(sim._model, sim._data)
        mujoco.mj_objectVelocity(sim._model, sim._data, mujoco.mjtObj.mjOBJ_BODY, mj_bid, vel6, 0)
        np.testing.assert_allclose(vel6[:3], [0.0, 0.0, 2.0], atol=1e-6)
        np.testing.assert_allclose(vel6[3:], [0.0, 0.0, 0.0], atol=1e-6)
        sim.step()
        mujoco.mj_forward(sim._model, sim._data)
        com_after, _ = sim.get_body_base_pose(bid)
        np.testing.assert_allclose(com_after, com_before, atol=1e-4)

        # Combined COM translation + rotation matches round-trip, mj_objectVelocity, and motion.
        target_lin = np.array([0.4, -0.3, 0.2], dtype=float)
        target_ang = np.array([0.5, -1.0, 1.5], dtype=float)
        com_before, _ = sim.get_body_base_pose(bid)
        sim.set_mobile_base_velocity(bid, target_lin, target_ang)
        lin_v, ang_v = sim.get_body_base_velocity(bid)
        np.testing.assert_allclose(lin_v, target_lin, atol=1e-6)
        np.testing.assert_allclose(ang_v, target_ang, atol=1e-6)
        mujoco.mj_forward(sim._model, sim._data)
        mujoco.mj_objectVelocity(sim._model, sim._data, mujoco.mjtObj.mjOBJ_BODY, mj_bid, vel6, 0)
        np.testing.assert_allclose(vel6[:3], target_ang, atol=1e-6)
        np.testing.assert_allclose(vel6[3:], target_lin, atol=1e-6)
        sim.step()
        mujoco.mj_forward(sim._model, sim._data)
        com_after, _ = sim.get_body_base_pose(bid)
        np.testing.assert_allclose((com_after - com_before) / dt, target_lin, atol=2e-2)
    finally:
        sim.disconnect()
