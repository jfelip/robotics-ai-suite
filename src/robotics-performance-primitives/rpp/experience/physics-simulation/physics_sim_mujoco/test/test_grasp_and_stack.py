# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Physics quality tests: grasp-and-lift, box stacking, and hollow bucket drop."""

from pathlib import Path

from physics_sim_mujoco.PhysicsSimulationMujoco import PhysicsSimulationMujoco
import pytest

CUBE_URDF = """<?xml version="1.0"?>
<robot name="cube">
  <link name="cube">
    <inertial>
      <mass value="0.2"/>
      <inertia ixx="0.0002" ixy="0" ixz="0" iyy="0.0002" iyz="0" izz="0.0002"/>
    </inertial>
    <collision>
      <geometry><box size="0.05 0.05 0.05"/></geometry>
    </collision>
  </link>
</robot>
"""

GRIPPER_URDF = """<?xml version="1.0"?>
<robot name="lift_gripper">
  <link name="world_mount">
    <inertial>
      <mass value="5.0"/>
      <inertia ixx="0.1" ixy="0" ixz="0" iyy="0.1" iyz="0" izz="0.1"/>
    </inertial>
  </link>
  <link name="palm">
    <inertial>
      <mass value="1.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
  </link>
  <joint name="lift_z" type="prismatic">
    <parent link="world_mount"/>
    <child link="palm"/>
    <origin xyz="0 0 0.05" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-0.05" upper="0.4" effort="120.0" velocity="1.0"/>
  </joint>
  <link name="left_finger">
    <inertial>
      <mass value="0.1"/>
      <inertia ixx="0.0002" ixy="0" ixz="0" iyy="0.0002" iyz="0" izz="0.0002"/>
    </inertial>
    <collision>
      <origin xyz="0 0.01 0" rpy="0 0 0"/>
      <geometry><box size="0.05 0.02 0.05"/></geometry>
    </collision>
  </link>
  <link name="right_finger">
    <inertial>
      <mass value="0.1"/>
      <inertia ixx="0.0002" ixy="0" ixz="0" iyy="0.0002" iyz="0" izz="0.0002"/>
    </inertial>
    <collision>
      <origin xyz="0 -0.01 0" rpy="0 0 0"/>
      <geometry><box size="0.05 0.02 0.05"/></geometry>
    </collision>
  </link>
  <joint name="left_j" type="prismatic">
    <parent link="palm"/>
    <child link="left_finger"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="0.0" upper="0.06" effort="60.0" velocity="0.5"/>
  </joint>
  <joint name="right_j" type="prismatic">
    <parent link="palm"/>
    <child link="right_finger"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
    <axis xyz="0 -1 0"/>
    <limit lower="0.0" upper="0.06" effort="60.0" velocity="0.5"/>
  </joint>
</robot>
"""

HOLLOW_BUCKET_URDF = """<?xml version="1.0"?>
<robot name="hollow_bucket">
  <link name="bucket">
    <inertial>
      <mass value="2.0"/>
      <inertia ixx="0.05" ixy="0" ixz="0" iyy="0.05" iyz="0" izz="0.05"/>
    </inertial>
    <collision>
      <origin xyz="0 0 0.01" rpy="0 0 0"/>
      <geometry><box size="0.2 0.2 0.02"/></geometry>
    </collision>
    <collision>
      <origin xyz="0.09 0 0.08" rpy="0 0 0"/>
      <geometry><box size="0.02 0.2 0.14"/></geometry>
    </collision>
    <collision>
      <origin xyz="-0.09 0 0.08" rpy="0 0 0"/>
      <geometry><box size="0.02 0.2 0.14"/></geometry>
    </collision>
    <collision>
      <origin xyz="0 0.09 0.08" rpy="0 0 0"/>
      <geometry><box size="0.16 0.02 0.14"/></geometry>
    </collision>
    <collision>
      <origin xyz="0 -0.09 0.08" rpy="0 0 0"/>
      <geometry><box size="0.16 0.02 0.14"/></geometry>
    </collision>
  </link>
</robot>
"""


def test_gripper_grasps_and_lifts_cube(tmp_path: Path) -> None:
    """Two-finger gripper closes on a cube, lifts 20 cm, and holds without slipping."""
    cube_path = tmp_path / 'cube.urdf'
    cube_path.write_text(CUBE_URDF, encoding='utf-8')
    grip_path = tmp_path / 'gripper.urdf'
    grip_path.write_text(GRIPPER_URDF, encoding='utf-8')

    sim = PhysicsSimulationMujoco(timestep=1.0 / 240.0, use_gui=False)
    try:
        sim.add_body('floor', '', fix_base=True)
        grip_id = sim.add_body('gripper', str(grip_path), fix_base=True, agent=True)
        sim.set_body_joints(grip_id, [0, 1, 2], [0.0, 0.045, 0.045])
        cube_id = sim.add_body('cube', str(cube_path), position=(0.0, 0.0, 0.026), fix_base=False)
        sim.build()

        # Close fingers around the 5 cm cube.
        for _ in range(180):
            sim.set_joint_command(grip_id, [0, 1, 2], [0.0, 0.020, 0.020], 'joint_pos')
            sim.step()

        # Lift vertically to 0.25 m.
        for _ in range(240):
            sim.set_joint_command(grip_id, [0, 1, 2], [0.20, 0.020, 0.020], 'joint_pos')
            sim.step()

        pose = sim.get_link_pose(cube_id, 'cube')
        assert pose is not None
        assert pose[0][2] > 0.18
    finally:
        sim.disconnect()


def test_two_cube_stack_and_hollow_bucket_drop(tmp_path: Path) -> None:
    """Stacked cubes stay upright and a cube dropped into a hollow bucket enters it."""
    cube_path = tmp_path / 'cube.urdf'
    cube_path.write_text(CUBE_URDF, encoding='utf-8')
    bucket_path = tmp_path / 'bucket.urdf'
    bucket_path.write_text(HOLLOW_BUCKET_URDF, encoding='utf-8')

    sim = PhysicsSimulationMujoco(timestep=1.0 / 240.0, use_gui=False)
    try:
        sim.add_body('floor', '', fix_base=True)
        c1 = sim.add_body('cube1', str(cube_path), position=(-0.4, 0.0, 0.026), fix_base=False)
        c2 = sim.add_body('cube2', str(cube_path), position=(-0.4, 0.0, 0.078), fix_base=False)
        sim.add_body('bucket', str(bucket_path), position=(0.4, 0.0, 0.0), fix_base=True)
        inside = sim.add_body(
            'inside', str(cube_path), position=(0.4, 0.0, 0.25), fix_base=False
        )
        sim.build()

        for _ in range(360):
            sim.step()

        p1 = sim.get_link_pose(c1, 'cube')[0]
        p2 = sim.get_link_pose(c2, 'cube')[0]
        p_in = sim.get_link_pose(inside, 'cube')[0]

        assert p1[2] == pytest.approx(0.025, abs=0.005)
        assert p2[2] == pytest.approx(0.075, abs=0.008)
        # Cube dropped into hollow bucket rests on the 2 cm bucket bottom (z ~ 0.045),
        # well below the 15 cm rim height (proving no convex-hull lid!).
        assert p_in[2] == pytest.approx(0.045, abs=0.01)
    finally:
        sim.disconnect()
