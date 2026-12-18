# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Unit tests for save/load state, reset, set_body_pose, and weld attachments."""

from pathlib import Path

import numpy as np
from physics_sim_mujoco.PhysicsSimulationMujoco import PhysicsSimulationMujoco
import pytest

BOX_OFFSET_URDF = """<?xml version="1.0"?>
<robot name="box_offset">
  <link name="box_link">
    <inertial>
      <origin xyz="0.05 0 0" rpy="0 0 0"/>
      <mass value="1.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
    <collision>
      <geometry><box size="0.1 0.1 0.1"/></geometry>
    </collision>
  </link>
</robot>
"""

SLIDER_URDF = """<?xml version="1.0"?>
<robot name="slider">
  <link name="base">
    <inertial>
      <mass value="5.0"/>
      <inertia ixx="0.1" ixy="0" ixz="0" iyy="0.1" iyz="0" izz="0.1"/>
    </inertial>
  </link>
  <link name="carriage">
    <inertial>
      <mass value="1.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
    <collision>
      <geometry><box size="0.1 0.1 0.1"/></geometry>
    </collision>
  </link>
  <joint name="slide" type="prismatic">
    <parent link="base"/>
    <child link="carriage"/>
    <origin xyz="0 0 0.5" rpy="0 0 0"/>
    <axis xyz="1 0 0"/>
    <limit lower="-1.0" upper="1.0" effort="200.0" velocity="2.0"/>
  </joint>
</robot>
"""


def test_set_body_pose_uses_base_link_frame_and_save_load_state(tmp_path: Path) -> None:
    """set_body_pose sets base link origin; save/load restores exact state."""
    box_path = tmp_path / 'box.urdf'
    box_path.write_text(BOX_OFFSET_URDF, encoding='utf-8')
    sim = PhysicsSimulationMujoco(timestep=1.0 / 240.0, use_gui=False)
    try:
        bid = sim.add_body('box', str(box_path), position=(0.0, 0.0, 1.0), fix_base=False)
        sim.build()

        sim.set_body_pose(bid, [0.3, -0.2, 0.8], [0.0, 0.0, 0.0, 1.0])
        pose = sim.get_link_pose(bid, 'box_link')
        assert pose is not None
        np.testing.assert_allclose(pose[0], [0.3, -0.2, 0.8], atol=1e-5)

        sim.save_state()
        for _ in range(60):
            sim.step()
        fallen_pose = sim.get_link_pose(bid, 'box_link')
        assert fallen_pose is not None
        assert fallen_pose[0][2] < 0.7

        sim.load_state()
        restored_pose = sim.get_link_pose(bid, 'box_link')
        assert restored_pose is not None
        np.testing.assert_allclose(restored_pose[0], [0.3, -0.2, 0.8], atol=1e-5)

        sim.reset()
        assert sim.t == pytest.approx(0.0)
        reset_pose = sim.get_link_pose(bid, 'box_link')
        assert reset_pose is not None
        np.testing.assert_allclose(reset_pose[0], [-0.05, 0.0, 1.0], atol=1e-5)
    finally:
        sim.disconnect()


def test_attach_and_detach_body(tmp_path: Path) -> None:
    """Attached child moves with parent link and falls again after detach."""
    slider_path = tmp_path / 'slider.urdf'
    slider_path.write_text(SLIDER_URDF, encoding='utf-8')
    box_path = tmp_path / 'box.urdf'
    box_path.write_text(BOX_OFFSET_URDF, encoding='utf-8')

    sim = PhysicsSimulationMujoco(timestep=1.0 / 240.0, use_gui=False)
    try:
        slider_id = sim.add_body('slider', str(slider_path), fix_base=True, agent=True)
        # Pre-build set_body_joints should be applied cleanly during build().
        sim.set_body_joints(slider_id, [0], [0.1])
        box_id = sim.add_body('box', str(box_path), position=(0.1, 0.0, 0.35), fix_base=False)
        sim.build()

        pos_before = sim.get_body_joints(slider_id, [0])
        assert pos_before[0] == pytest.approx(0.1, abs=1e-5)

        sim.attach_body(slider_id, 'carriage', box_id)
        for _ in range(180):
            sim.set_body_joints_control_command(slider_id, [0], [0.4], 'joint_pos')
            sim.step()

        box_pose = sim.get_link_pose(box_id, 'box_link')
        assert box_pose is not None
        assert box_pose[0][0] > 0.25
        assert box_pose[0][2] == pytest.approx(0.35, abs=0.04)

        assert sim.detach_body(box_id) is True
        assert sim.detach_body(box_id) is False
        z_before_drop = sim.get_link_pose(box_id, 'box_link')[0][2]
        for _ in range(80):
            sim.step()
        z_after_drop = sim.get_link_pose(box_id, 'box_link')[0][2]
        assert z_after_drop < z_before_drop - 0.15
    finally:
        sim.disconnect()


def test_attach_body_contract_options_and_validation(tmp_path: Path) -> None:
    """attach_body honors full contract signature and rejects unsupported args."""
    slider_path = tmp_path / 'slider.urdf'
    slider_path.write_text(SLIDER_URDF, encoding='utf-8')
    box_path = tmp_path / 'box.urdf'
    box_path.write_text(BOX_OFFSET_URDF, encoding='utf-8')

    sim = PhysicsSimulationMujoco(timestep=1.0 / 240.0, use_gui=False)
    try:
        slider_id = sim.add_body('slider', str(slider_path), fix_base=True, agent=True)
        box_id = sim.add_body('box', str(box_path), position=(0.0, 0.0, 0.5), fix_base=False)
        sim.build()

        with pytest.raises(ValueError):
            sim.attach_body(slider_id, 'carriage', slider_id, '')
        with pytest.raises(ValueError):
            sim.attach_body(slider_id, 'carriage', box_id, '', max_force=50.0)
        with pytest.raises(ValueError):
            sim.attach_body(slider_id, 'carriage', box_id, 'missing_link')
        with pytest.raises(ValueError):
            sim.attach_body(999, '', box_id, '')

        # Empty child_link_name resolves to base link; disable_collisions=False keeps contacts.
        sim.attach_body(
            slider_id, 'carriage', box_id, '', disable_collisions=False, max_force=None
        )
        with pytest.raises(ValueError):
            sim.attach_body(slider_id, 'carriage', box_id, '')
        sim.step()
        contacts_enabled = [
            c for c in sim.get_contacts()
            if {c['body_a'], c['body_b']} == {'slider', 'box'}
        ]
        assert len(contacts_enabled) > 0

        assert sim.detach_body(box_id) is True
        sim.attach_body(
            slider_id, 'carriage', box_id, 'box_link', disable_collisions=True, max_force=None
        )
        sim.step()
        contacts_disabled = [
            c for c in sim.get_contacts()
            if {c['body_a'], c['body_b']} == {'slider', 'box'}
        ]
        assert len(contacts_disabled) == 0
    finally:
        sim.disconnect()


def test_load_state_rebuilds_when_attachment_definition_changes(tmp_path: Path) -> None:
    """load_state rebuilds welds when parent, link, or relative pose changed."""
    slider_path = tmp_path / 'slider.urdf'
    slider_path.write_text(SLIDER_URDF, encoding='utf-8')
    box_path = tmp_path / 'box.urdf'
    box_path.write_text(BOX_OFFSET_URDF, encoding='utf-8')

    sim = PhysicsSimulationMujoco(timestep=1.0 / 240.0, use_gui=False)
    try:
        slider_id = sim.add_body('slider', str(slider_path), fix_base=True, agent=True)
        box_id = sim.add_body('box', str(box_path), position=(0.0, 0.0, 0.35), fix_base=False)
        sim.build()

        sim.attach_body(slider_id, 'carriage', box_id, '')
        sim.save_state()

        # Re-attach the same child at a different relative pose.
        assert sim.detach_body(box_id) is True
        sim.set_body_pose(box_id, [0.4, 0.0, 0.35], [0.0, 0.0, 0.0, 1.0])
        sim.attach_body(slider_id, 'carriage', box_id, '')
        for _ in range(30):
            sim.step()
        assert sim.get_link_pose(box_id, 'box_link')[0][0] > 0.3

        # Loading saved state must rebuild the original weld at x ~ -0.05 (link origin).
        sim.load_state()
        for _ in range(60):
            sim.step()
        restored = sim.get_link_pose(box_id, 'box_link')
        assert restored is not None
        assert restored[0][0] == pytest.approx(-0.05, abs=0.02)
        assert restored[0][2] == pytest.approx(0.35, abs=0.03)
    finally:
        sim.disconnect()


def test_load_state_handles_spawn_and_body_replacement_by_id(tmp_path: Path) -> None:
    """load_state restores surviving bodies by stable ID across topology changes."""
    box_path = tmp_path / 'box.urdf'
    box_path.write_text(BOX_OFFSET_URDF, encoding='utf-8')

    sim = PhysicsSimulationMujoco(timestep=1.0 / 240.0, use_gui=False)
    try:
        sim.set_gravity(0.0, 0.0, 0.0)
        box_a = sim.add_body('box_a', str(box_path), position=(0.0, 0.0, 1.0), fix_base=False)
        box_b = sim.add_body('box_b', str(box_path), position=(1.0, 0.0, 1.0), fix_base=False)
        sim.build()

        sim.set_body_pose(box_a, [0.2, 0.0, 1.0], [0.0, 0.0, 0.0, 1.0])
        sim.set_body_pose(box_b, [1.2, 0.0, 1.0], [0.0, 0.0, 0.0, 1.0])
        sim.save_state()

        # Spawn a new body (changes qpos/qvel shapes) and move box_a.
        box_extra = sim.add_body(
            'box_extra', str(box_path), position=(2.0, 0.0, 1.0), fix_base=False
        )
        sim.set_body_pose(box_a, [0.9, 0.5, 1.0], [0.0, 0.0, 0.0, 1.0])
        sim.load_state()
        np.testing.assert_allclose(
            sim.get_link_pose(box_a, 'box_link')[0], [0.2, 0.0, 1.0], atol=1e-5
        )

        # Replace box_b with same-sized box_c; box_b's state must not overwrite box_c.
        sim.remove_body(box_extra)
        sim.remove_body(box_b)
        box_c = sim.add_body('box_c', str(box_path), position=(3.0, 0.0, 1.0), fix_base=False)
        sim.set_body_pose(box_c, [3.5, 0.2, 1.0], [0.0, 0.0, 0.0, 1.0])
        sim.set_body_pose(box_a, [0.8, 0.4, 1.0], [0.0, 0.0, 0.0, 1.0])

        sim.load_state()
        np.testing.assert_allclose(
            sim.get_link_pose(box_a, 'box_link')[0], [0.2, 0.0, 1.0], atol=1e-5
        )
        np.testing.assert_allclose(
            sim.get_link_pose(box_c, 'box_link')[0], [3.5, 0.2, 1.0], atol=1e-5
        )
    finally:
        sim.disconnect()


def test_load_state_restores_actuator_mode_and_gains(tmp_path: Path) -> None:
    """load_state restores actuator gains/biases/ctrl after a control mode switch."""
    slider_path = tmp_path / 'slider.urdf'
    slider_path.write_text(SLIDER_URDF, encoding='utf-8')

    sim = PhysicsSimulationMujoco(timestep=1.0 / 240.0, use_gui=False)
    try:
        slider_id = sim.add_body('slider', str(slider_path), fix_base=True, agent=True)
        sim.build()

        for _ in range(120):
            sim.set_body_joints_control_command(slider_id, [0], [0.4], 'joint_pos')
            sim.step()
        assert sim.get_body_joints(slider_id, [0])[0] == pytest.approx(0.4, abs=0.02)

        sim.save_state()

        # Switch to torque mode driving the carriage negative.
        for _ in range(60):
            sim.set_body_joints_control_command(slider_id, [0], [-20.0], 'joint_eff')
            sim.step()
        assert sim.get_body_joints(slider_id, [0])[0] < 0.25

        # Restoring state must also restore position-mode actuator gains and target.
        sim.load_state()
        for _ in range(60):
            sim.step()
        assert sim.get_body_joints(slider_id, [0])[0] == pytest.approx(0.4, abs=0.02)
    finally:
        sim.disconnect()


def test_fixed_body_pose_preserved_across_rebuild_and_save_load(tmp_path: Path) -> None:
    """Fixed-root set_body_pose survives rebuilds, save/load, and resets on reset()."""
    box_path = tmp_path / 'box.urdf'
    box_path.write_text(BOX_OFFSET_URDF, encoding='utf-8')

    sim = PhysicsSimulationMujoco(timestep=1.0 / 240.0, use_gui=False)
    try:
        fixed_id = sim.add_body('fixed', str(box_path), position=(0.0, 0.0, 0.5), fix_base=True)
        sim.build()

        sim.set_body_pose(fixed_id, [0.5, -0.3, 0.8], [0.0, 0.0, 0.0, 1.0])
        np.testing.assert_allclose(
            sim.get_link_pose(fixed_id, 'box_link')[0], [0.5, -0.3, 0.8], atol=1e-5
        )

        # Runtime spawn and removal rebuild the model; fixed pose must stay intact.
        dyn_id = sim.add_body('dyn', str(box_path), position=(0.0, 0.0, 2.0), fix_base=False)
        np.testing.assert_allclose(
            sim.get_link_pose(fixed_id, 'box_link')[0], [0.5, -0.3, 0.8], atol=1e-5
        )
        sim.remove_body(dyn_id)
        np.testing.assert_allclose(
            sim.get_link_pose(fixed_id, 'box_link')[0], [0.5, -0.3, 0.8], atol=1e-5
        )

        # save_state / load_state restores moved fixed-root transform.
        sim.save_state()
        sim.set_body_pose(fixed_id, [1.2, 0.4, 0.9], [0.0, 0.0, 0.0, 1.0])
        sim.load_state()
        np.testing.assert_allclose(
            sim.get_link_pose(fixed_id, 'box_link')[0], [0.5, -0.3, 0.8], atol=1e-5
        )

        # reset() restores original add_body placement (link origin = COM - [0.05, 0, 0]).
        sim.reset()
        np.testing.assert_allclose(
            sim.get_link_pose(fixed_id, 'box_link')[0], [-0.05, 0.0, 0.5], atol=1e-5
        )
    finally:
        sim.disconnect()


def test_reset_restores_prebuild_initial_joint_values(tmp_path: Path) -> None:
    """reset() restores pre-build set_body_joints values even after rebuilds."""
    slider_path = tmp_path / 'slider.urdf'
    slider_path.write_text(SLIDER_URDF, encoding='utf-8')
    box_path = tmp_path / 'box.urdf'
    box_path.write_text(BOX_OFFSET_URDF, encoding='utf-8')

    sim = PhysicsSimulationMujoco(timestep=1.0 / 240.0, use_gui=False)
    try:
        slider_id = sim.add_body('slider', str(slider_path), fix_base=True, agent=True)
        sim.set_body_joints(slider_id, [0], [0.15])
        sim.build()
        assert sim.get_link_pose(slider_id, 'carriage')[0][0] == pytest.approx(0.15, abs=1e-5)

        sim.set_body_joints(slider_id, [0], [0.5])
        assert sim.get_body_joints(slider_id, [0])[0] == pytest.approx(0.5, abs=1e-5)
        assert sim.get_link_pose(slider_id, 'carriage')[0][0] == pytest.approx(0.5, abs=1e-5)

        sim.reset()
        assert sim.get_body_joints(slider_id, [0])[0] == pytest.approx(0.15, abs=1e-5)
        assert sim.get_link_pose(slider_id, 'carriage')[0][0] == pytest.approx(0.15, abs=1e-5)

        # Also verify after a runtime spawn triggers a model rebuild.
        sim.set_body_joints(slider_id, [0], [0.6])
        sim.add_body('extra', str(box_path), position=(0.0, 0.0, 2.0), fix_base=False)
        assert sim.get_body_joints(slider_id, [0])[0] == pytest.approx(0.6, abs=1e-5)
        sim.reset()
        assert sim.get_body_joints(slider_id, [0])[0] == pytest.approx(0.15, abs=1e-5)
        assert sim.get_link_pose(slider_id, 'carriage')[0][0] == pytest.approx(0.15, abs=1e-5)
    finally:
        sim.disconnect()


def test_load_state_preserves_new_body_when_attachments_change(tmp_path: Path) -> None:
    """load_state preserves bodies spawned after save_state even on attachment rebuild."""
    slider_path = tmp_path / 'slider.urdf'
    slider_path.write_text(SLIDER_URDF, encoding='utf-8')
    box_path = tmp_path / 'box.urdf'
    box_path.write_text(BOX_OFFSET_URDF, encoding='utf-8')

    sim = PhysicsSimulationMujoco(timestep=1.0 / 240.0, use_gui=False)
    try:
        sim.set_gravity(0.0, 0.0, 0.0)
        slider_id = sim.add_body('slider', str(slider_path), fix_base=True, agent=True)
        child_id = sim.add_body('child', str(box_path), position=(0.0, 0.0, 0.5), fix_base=False)
        sim.build()

        sim.save_state()

        # Spawn a new body after save_state, move it, and add an attachment.
        extra_id = sim.add_body('extra', str(box_path), position=(1.0, 0.0, 1.0), fix_base=False)
        sim.set_body_pose(extra_id, [2.5, -0.4, 1.3], [0.0, 0.0, 0.0, 1.0])
        sim.set_mobile_base_velocity(extra_id, [0.3, -0.2, 0.0], [0.0, 0.0, 0.5])
        sim.attach_body(slider_id, 'carriage', child_id)

        # Loading state changes attachments back (triggering rebuild), yet must
        # keep the newly spawned body's current pose and velocity.
        sim.load_state()
        np.testing.assert_allclose(
            sim.get_link_pose(extra_id, 'box_link')[0], [2.5, -0.4, 1.3], atol=1e-5
        )
        lin_vel, ang_vel = sim.get_body_base_velocity(extra_id)
        np.testing.assert_allclose(lin_vel, [0.3, -0.2, 0.0], atol=1e-5)
        np.testing.assert_allclose(ang_vel, [0.0, 0.0, 0.5], atol=1e-5)
    finally:
        sim.disconnect()
