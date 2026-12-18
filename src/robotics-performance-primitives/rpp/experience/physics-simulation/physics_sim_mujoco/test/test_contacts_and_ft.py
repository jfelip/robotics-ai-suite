# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Unit tests for contact wrench extraction and 6-axis F/T sensors."""

from pathlib import Path

import numpy as np
from physics_sim_mujoco.PhysicsSimulationMujoco import PhysicsSimulationMujoco
import pytest

BOX_URDF = """<?xml version="1.0"?>
<robot name="weight_box">
  <link name="box_link">
    <inertial>
      <mass value="2.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
    <collision>
      <geometry><box size="0.1 0.1 0.1"/></geometry>
    </collision>
  </link>
</robot>
"""

FT_RIG_URDF = """<?xml version="1.0"?>
<robot name="ft_rig">
  <link name="mount">
    <inertial>
      <mass value="1.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
  </link>
  <link name="payload">
    <inertial>
      <origin xyz="0 0 -0.1" rpy="0 0 0"/>
      <mass value="1.5"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
  </link>
  <joint name="ft_joint" type="fixed">
    <parent link="mount"/>
    <child link="payload"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
  </joint>
</robot>
"""


def test_resting_box_contact_schema_and_weight(tmp_path: Path) -> None:
    """Resting 2 kg box reports contact schema and ~19.62 N total vertical force."""
    box_path = tmp_path / 'box.urdf'
    box_path.write_text(BOX_URDF, encoding='utf-8')
    sim = PhysicsSimulationMujoco(timestep=1.0 / 240.0, use_gui=False)
    try:
        sim.add_body('floor', '', fix_base=True)
        sim.add_body('box', str(box_path), position=(0.0, 0.0, 0.055), fix_base=False)
        sim.build()
        for _ in range(240):
            sim.step()

        contacts = sim.get_contacts()
        assert len(contacts) > 0
        expected_keys = {
            'position', 'normal', 'force', 'torque',
            'body_a', 'body_b', 'link_a', 'link_b', 'frame_id',
        }
        total_fz = 0.0
        for con in contacts:
            assert set(con.keys()) == expected_keys
            assert con['frame_id'] == 'world'
            assert {con['body_a'], con['body_b']} == {'floor', 'box'}
            total_fz += abs(con['force'][2])
        assert total_fz == pytest.approx(2.0 * 9.81, rel=0.1)
    finally:
        sim.disconnect()


def test_6d_force_torque_sensor_measures_payload_weight(tmp_path: Path) -> None:
    """A 6d_force_torque sensor measures the weight of a 1.5 kg attached payload."""
    rig_path = tmp_path / 'ft_rig.urdf'
    rig_path.write_text(FT_RIG_URDF, encoding='utf-8')
    sim = PhysicsSimulationMujoco(timestep=1.0 / 240.0, use_gui=False)
    try:
        sensors = [{
            'type': '6d_force_torque',
            'name': 'wrist_ft',
            'joint': 'ft_joint',
            'frame_id': 'payload',
        }]
        rig_id = sim.add_body(
            'rig', str(rig_path), position=(0.0, 0.0, 1.0), fix_base=True, sensors=sensors
        )
        assert 'wrist_ft' in sim.body_ft_sensors[rig_id]
        sim.build()
        for _ in range(20):
            sim.step()
        sim.update_body_states()
        wrench = sim.body_ft_sensors[rig_id]['wrist_ft'].data
        assert len(wrench) == 6
        assert abs(float(wrench[2])) == pytest.approx(1.5 * 9.81, rel=0.05)
        assert np.linalg.norm(wrench[:2]) < 0.1
    finally:
        sim.disconnect()
