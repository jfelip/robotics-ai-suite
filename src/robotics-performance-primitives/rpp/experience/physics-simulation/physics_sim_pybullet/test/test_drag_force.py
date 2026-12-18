# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Link poses, subtree masses and viewer drag forces on the PyBullet provider."""

import numpy as np
from physics_sim_py.drag_controller import DragController, DragParams
from physics_sim_pybullet.PhysicsSimulationPyBullet import PhysicsSimulationPyBullet
import pybullet as p
import pytest

TIMESTEP = 1.0 / 240.0

BOX_URDF = """<robot name="box">
  <link name="box_link">
    <inertial>
      <origin xyz="0.05 0 0"/>
      <mass value="1.0"/>
      <inertia ixx="0.002" iyy="0.002" izz="0.002" ixy="0" ixz="0" iyz="0"/>
    </inertial>
    <visual><geometry><box size="0.1 0.1 0.1"/></geometry></visual>
    <collision><geometry><box size="0.1 0.1 0.1"/></geometry></collision>
  </link>
</robot>
"""

ARM_URDF = """<robot name="arm">
  <link name="base">
    <inertial><mass value="2.0"/>
      <inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><geometry><box size="0.1 0.1 0.1"/></geometry></visual>
  </link>
  <link name="upper">
    <inertial><origin xyz="0.25 0 0"/><mass value="1.0"/>
      <inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><origin xyz="0.25 0 0"/><geometry><box size="0.5 0.05 0.05"/></geometry></visual>
  </link>
  <link name="lower">
    <inertial><origin xyz="0.25 0 0"/><mass value="0.5"/>
      <inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><origin xyz="0.25 0 0"/><geometry><box size="0.5 0.05 0.05"/></geometry></visual>
  </link>
  <joint name="shoulder" type="revolute">
    <parent link="base"/><child link="upper"/><origin xyz="0 0 0.1"/><axis xyz="0 0 1"/>
    <limit lower="-3" upper="3" effort="10" velocity="5"/>
  </joint>
  <joint name="elbow" type="revolute">
    <parent link="upper"/><child link="lower"/><origin xyz="0.5 0 0"/><axis xyz="0 0 1"/>
    <limit lower="-3" upper="3" effort="10" velocity="5"/>
  </joint>
</robot>
"""


@pytest.fixture
def sim():
    simulation = PhysicsSimulationPyBullet(TIMESTEP, False, 1)
    yield simulation
    simulation.disconnect()


def write(tmp_path, name, text):
    path = tmp_path / name
    path.write_text(text, encoding='utf-8')
    return str(path)


def test_link_pose_is_the_frame_of_links_info(sim, tmp_path):
    # The arm first: computing its self-collision pairs steps the world.
    arm = sim.add_body('arm', write(tmp_path, 'arm.urdf', ARM_URDF), fix_base=True)
    box = sim.add_body('box', write(tmp_path, 'box.urdf', BOX_URDF), (0.0, 0.0, 1.0))
    for body in (box, arm):
        for info in sim.get_links_info(body):
            pos, quat = sim.get_link_pose(body, info['name'])
            np.testing.assert_allclose(pos, info['position'], atol=1e-9)
            np.testing.assert_allclose(quat, info['orientation'], atol=1e-9)
    # The base inertial frame is offset, so the link frame is not the centre of mass.
    pos, _ = sim.get_link_pose(box, 'box_link')
    np.testing.assert_allclose(pos, [-0.05, 0.0, 1.0], atol=1e-9)


def test_subtree_mass(sim, tmp_path):
    arm = sim.add_body('arm', write(tmp_path, 'arm.urdf', ARM_URDF), (0.0, 0.0, 1.0))
    assert sim.get_link_subtree_mass(arm, 'base') == pytest.approx(3.5)
    assert sim.get_link_subtree_mass(arm, 'upper') == pytest.approx(1.5)
    assert sim.get_link_subtree_mass(arm, 'lower') == pytest.approx(0.5)
    with pytest.raises(ValueError):
        sim.get_link_subtree_mass(arm, 'missing')


def drag_for(sim, body, link, anchor, target, seconds, controller=None):
    drag = controller or DragController(DragParams())
    drag.command('body', link, anchor, target, 1.0, 0.0)
    mass = sim.get_link_subtree_mass(body, link)
    for _ in range(int(seconds / TIMESTEP)):
        pos, quat = sim.get_link_pose(body, link)
        force, point = drag.compute(pos, quat, mass, TIMESTEP)
        sim.apply_external_force(body, link, force, point)
        sim.step()
    pos, quat = sim.get_link_pose(body, link)
    return drag.anchor_world(pos, quat)


def test_drag_brings_a_free_body_to_the_target(sim, tmp_path):
    box = sim.add_body('box', write(tmp_path, 'box.urdf', BOX_URDF), (0.0, 0.0, 1.0))
    target = np.array([0.3, 0.2, 1.1])
    anchor = drag_for(sim, box, 'box_link', (0.0, 0.0, 0.05), target, 3.0)
    assert np.linalg.norm(anchor - target) < 0.02


def test_drag_turns_a_robot_link(sim, tmp_path):
    arm = sim.add_body('arm', write(tmp_path, 'arm.urdf', ARM_URDF), fix_base=True, agent=True)
    # Free joints: the force alone moves the link, without PyBullet's default joint motors.
    p.setJointMotorControlArray(arm, [0, 1], p.VELOCITY_CONTROL, forces=[0.0, 0.0],
                                physicsClientId=sim.sim_id)
    before = sim.get_link_pose(arm, 'lower')[0]
    after = drag_for(sim, arm, 'lower', (0.5, 0.0, 0.0), (0.4, 0.6, 0.1), 2.0)
    assert np.linalg.norm(after - (before + [0.5, 0.0, 0.0])) > 0.1


def test_bodies_with_and_without_joints_are_removed(sim, tmp_path):
    box = sim.add_body('box', write(tmp_path, 'box.urdf', BOX_URDF), (0.0, 0.0, 1.0))
    arm = sim.add_body('arm', write(tmp_path, 'arm.urdf', ARM_URDF), fix_base=True)
    sim.remove_body(box)
    sim.remove_body(arm)
    assert box not in sim.pb_bodies and arm not in sim.pb_bodies
    assert arm not in sim.pb_joint_indices and arm not in sim.body_joint_names
    assert p.getNumBodies(physicsClientId=sim.sim_id) == 0


def test_set_body_pose_places_the_base_link_frame(sim, tmp_path):
    box = sim.add_body('box', write(tmp_path, 'box.urdf', BOX_URDF), (0.0, 0.0, 1.0))
    orientation = p.getQuaternionFromEuler((0.0, 0.0, 0.5))
    sim.set_body_pose(box, (0.3, -0.2, 0.7), orientation)
    link = next(entry for entry in sim.get_links_info(box) if entry['name'] == 'box_link')
    assert np.allclose(link['position'], (0.3, -0.2, 0.7), atol=1e-9)
    assert np.allclose(np.abs(np.dot(link['orientation'], orientation)), 1.0, atol=1e-9)
