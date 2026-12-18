# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Unit tests for position, velocity, torque, admittance, and mimic control."""

from pathlib import Path

from physics_sim_mujoco.PhysicsSimulationMujoco import PhysicsSimulationMujoco
import pytest

ARM_URDF = """<?xml version="1.0"?>
<robot name="two_dof_arm">
  <link name="base">
    <inertial>
      <mass value="5.0"/>
      <inertia ixx="0.1" ixy="0" ixz="0" iyy="0.1" iyz="0" izz="0.1"/>
    </inertial>
  </link>
  <link name="link1">
    <inertial>
      <origin xyz="0.25 0 0" rpy="0 0 0"/>
      <mass value="1.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.02" iyz="0" izz="0.02"/>
    </inertial>
    <collision>
      <origin xyz="0.25 0 0" rpy="0 0 0"/>
      <geometry><box size="0.5 0.05 0.05"/></geometry>
    </collision>
  </link>
  <joint name="joint1" type="revolute">
    <parent link="base"/>
    <child link="link1"/>
    <origin xyz="0 0 0.5" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-2.5" upper="2.5" effort="80.0" velocity="3.0"/>
  </joint>
  <link name="finger_left">
    <inertial>
      <mass value="0.1"/>
      <inertia ixx="0.0005" ixy="0" ixz="0" iyy="0.0005" iyz="0" izz="0.0005"/>
    </inertial>
  </link>
  <link name="finger_right">
    <inertial>
      <mass value="0.1"/>
      <inertia ixx="0.0005" ixy="0" ixz="0" iyy="0.0005" iyz="0" izz="0.0005"/>
    </inertial>
  </link>
  <joint name="finger_joint1" type="prismatic">
    <parent link="link1"/>
    <child link="finger_left"/>
    <origin xyz="0.5 0 0" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="0.0" upper="0.04" effort="40.0" velocity="0.2"/>
  </joint>
  <joint name="finger_joint2" type="prismatic">
    <parent link="link1"/>
    <child link="finger_right"/>
    <origin xyz="0.5 0 0" rpy="0 0 0"/>
    <axis xyz="0 -1 0"/>
    <limit lower="0.0" upper="0.04" effort="40.0" velocity="0.2"/>
    <mimic joint="finger_joint1" multiplier="1.0" offset="0.0"/>
  </joint>
</robot>
"""


def _write_arm(tmp_path: Path) -> str:
    path = tmp_path / 'arm.urdf'
    path.write_text(ARM_URDF, encoding='utf-8')
    return str(path)


def test_position_and_mimic_tracking(tmp_path: Path) -> None:
    """Position command tracks target and mimic finger follows parent."""
    arm_path = _write_arm(tmp_path)
    sim = PhysicsSimulationMujoco(timestep=1.0 / 240.0, use_gui=False)
    try:
        arm_id = sim.add_body('arm', arm_path, fix_base=True, agent=True)
        assert sim.body_joint_names[arm_id] == ['joint1', 'finger_joint1', 'finger_joint2']
        assert 2 in sim.body_joint_mimic_map[arm_id]
        assert sim.body_joint_mimic_map[arm_id][2]['parent_idx'] == 1

        sim.build()
        for _ in range(240):
            sim.set_body_joints_control_command(arm_id, [0, 1], [0.6, 0.03], 'joint_pos')
            sim.step()
        pos = sim.get_body_joints(arm_id, [0, 1, 2])
        assert pos[0] == pytest.approx(0.6, abs=0.02)
        assert pos[1] == pytest.approx(0.03, abs=0.002)
        assert pos[2] == pytest.approx(0.03, abs=0.003)
    finally:
        sim.disconnect()


@pytest.mark.parametrize('vel_mode', ['damping', 'integrated_position', None])
def test_velocity_modes(tmp_path: Path, vel_mode) -> None:
    """Damping, integrated_position, and default velocity modes track and stop cleanly."""
    arm_path = _write_arm(tmp_path)
    sim = PhysicsSimulationMujoco(timestep=1.0 / 240.0, use_gui=False)
    try:
        opts = {'velocity_command_mode': vel_mode} if vel_mode is not None else {}
        arm_id = sim.add_body('arm', arm_path, fix_base=True, agent=True, options=opts)
        sim.build()
        target_vel = 0.5
        for _ in range(120):
            sim.set_body_joints_control_command(arm_id, [0], [target_vel], 'joint_vel')
            sim.step()
        sim.update_body_states()
        pos = sim.get_body_joints(arm_id, [0])
        vel = sim.body_joint_states[arm_id]['vel']
        assert pos[0] > 0.20
        assert vel[0] == pytest.approx(target_vel, abs=0.05)

        # Commanding zero velocity should stop without overshoot.
        for _ in range(60):
            sim.set_body_joints_control_command(arm_id, [0], [0.0], 'joint_vel')
            sim.step()
        pos_stopped = sim.get_body_joints(arm_id, [0])
        assert abs(pos_stopped[0] - pos[0]) < 0.01
    finally:
        sim.disconnect()


def test_velocity_mode_advances_across_catchup_steps(tmp_path: Path) -> None:
    """Velocity command advances at full speed when multiple steps run per command."""
    arm_path = _write_arm(tmp_path)
    dt = 1.0 / 240.0
    sim = PhysicsSimulationMujoco(timestep=dt, use_gui=False)
    try:
        arm_id = sim.add_body('arm', arm_path, fix_base=True, agent=True)
        sim.build()
        target_vel = 0.5
        # Simulate catch-up stepping: one command every 4 physics steps for 0.5 s.
        for _ in range(30):
            sim.set_body_joints_control_command(arm_id, [0], [target_vel], 'joint_vel')
            for _ in range(4):
                sim.step()
        pos = sim.get_body_joints(arm_id, [0])[0]
        expected_pos = target_vel * (30 * 4 * dt)
        assert pos == pytest.approx(expected_pos, abs=0.015)
    finally:
        sim.disconnect()


def test_velocity_ramp_has_no_overshoot_or_accel_spike(tmp_path: Path) -> None:
    """Default velocity damping tracks a 5 rad/s^2 ramp without velocity overshoot."""
    arm_path = _write_arm(tmp_path)
    dt = 1.0 / 240.0
    sim = PhysicsSimulationMujoco(timestep=dt, use_gui=False)
    try:
        arm_id = sim.add_body('arm', arm_path, fix_base=True, agent=True)
        sim.build()
        vels = []
        for k in range(140):
            t = k * dt
            if t < 0.08:
                cmd = 5.0 * t
            elif t < 0.28:
                cmd = 0.40
            elif t < 0.36:
                cmd = max(0.0, 0.40 - 5.0 * (t - 0.28))
            else:
                cmd = 0.0
            sim.set_body_joints_control_command(arm_id, [0], [cmd], 'joint_vel')
            sim.step()
            sim.update_body_states()
            vels.append(sim.body_joint_states[arm_id]['vel'][0])

        assert max(vels) < 0.41
        # Smoothed finite-difference peak acceleration stays well below 8 rad/s^2.
        smooth = [sum(vels[i:i + 5]) / 5.0 for i in range(len(vels) - 4)]
        peak_acc = max(abs(smooth[i + 1] - smooth[i]) / dt for i in range(len(smooth) - 1))
        assert peak_acc < 6.5
    finally:
        sim.disconnect()


def test_velocity_soft_limit_barrier_avoids_hard_stop_spike(tmp_path: Path) -> None:
    """Soft joint-limit velocity clip prevents hard-stop acceleration spikes."""
    arm_path = _write_arm(tmp_path)
    dt = 1.0 / 240.0
    sim = PhysicsSimulationMujoco(timestep=dt, use_gui=False)
    try:
        arm_id = sim.add_body('arm', arm_path, fix_base=True, agent=True)
        sim.set_body_joints(arm_id, [0], [-2.1])
        sim.build()
        vels = []
        cmd = 0.0
        for _ in range(240):
            cmd = max(-1.5, cmd - 6.0 * dt)
            sim.set_body_joints_control_command(arm_id, [0], [cmd], 'joint_vel')
            sim.step()
            sim.update_body_states()
            vels.append(sim.body_joint_states[arm_id]['vel'][0])

        pos_final = sim.get_body_joints(arm_id, [0])[0]
        assert pos_final >= -2.51
        smooth = [sum(vels[i:i + 5]) / 5.0 for i in range(len(vels) - 4)]
        peak_acc = max(abs(smooth[i + 1] - smooth[i]) / dt for i in range(len(smooth) - 1))
        assert peak_acc < 7.5
    finally:
        sim.disconnect()


def test_velocity_mode_rejects_external_load_without_sag(tmp_path: Path) -> None:
    """Disturbance observer holds zero and slow velocities under payload force."""
    arm_path = _write_arm(tmp_path)
    dt = 1.0 / 240.0
    sim = PhysicsSimulationMujoco(timestep=dt, use_gui=False)
    try:
        arm_id = sim.add_body('arm', arm_path, fix_base=True, agent=True)
        sim.build()

        # Hold zero velocity under a 5 N downward payload at link1 tip.
        for _ in range(240):
            sim.set_body_joints_control_command(arm_id, [0], [0.0], 'joint_vel')
            sim.apply_external_force(arm_id, 'link1', [0.0, 0.0, -5.0], [0.5, 0.0, 0.5])
            sim.step()
        sim.update_body_states()
        assert abs(sim.body_joint_states[arm_id]['vel'][0]) < 1e-3

        # Track slow 0.02 rad/s motion accurately under the same payload.
        for _ in range(120):
            sim.set_body_joints_control_command(arm_id, [0], [0.02], 'joint_vel')
            sim.apply_external_force(arm_id, 'link1', [0.0, 0.0, -5.0], [0.5, 0.0, 0.5])
            sim.step()
        sim.update_body_states()
        assert sim.body_joint_states[arm_id]['vel'][0] == pytest.approx(0.02, abs=2e-3)
    finally:
        sim.disconnect()


def test_velocity_mode_stable_with_collinear_coupled_joints(tmp_path: Path) -> None:
    """Collinear coupled revolute joints settle smoothly without DOB ringing."""
    urdf = """<?xml version="1.0"?>
<robot name="coaxial_arm">
  <link name="base">
    <inertial><mass value="1.0"/>
      <inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/>
    </inertial>
  </link>
  <link name="mid">
    <inertial><origin xyz="0 0 0.1"/><mass value="0.2"/>
      <inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/>
    </inertial>
  </link>
  <link name="distal">
    <inertial><origin xyz="0.5 0 0.1"/><mass value="5.0"/>
      <inertia ixx="0.1" iyy="0.1" izz="0.1" ixy="0" ixz="0" iyz="0"/>
    </inertial>
  </link>
  <joint name="j1" type="revolute">
    <parent link="base"/><child link="mid"/>
    <origin xyz="0 0 0.2"/><axis xyz="0 0 1"/>
    <limit lower="-2.8" upper="2.8" effort="87.0" velocity="2.0"/>
  </joint>
  <joint name="j2" type="revolute">
    <parent link="mid"/><child link="distal"/>
    <origin xyz="0 0 0.2"/><axis xyz="0 0 1"/>
    <limit lower="-2.8" upper="2.8" effort="87.0" velocity="2.0"/>
  </joint>
</robot>
"""
    arm_path = tmp_path / 'coaxial_arm.urdf'
    arm_path.write_text(urdf, encoding='utf-8')
    dt = 1.0 / 240.0
    sim = PhysicsSimulationMujoco(timestep=dt, use_gui=False)
    try:
        arm_id = sim.add_body('coaxial', str(arm_path), fix_base=True, agent=True)
        sim.build()
        vels = []
        for step in range(360):
            cmd = [0.5, 0.0] if step < 24 else [0.0, 0.0]
            sim.set_body_joints_control_command(arm_id, [0, 1], cmd, 'joint_vel')
            sim.step()
            sim.update_body_states()
            vels.append(list(sim.body_joint_states[arm_id]['vel']))

        # No explosive acceleration and full settling to rest.
        peak_acc = max(
            abs(vels[i + 1][j] - vels[i][j]) / dt
            for i in range(len(vels) - 1)
            for j in (0, 1)
        )
        assert peak_acc < 100.0
        assert abs(vels[-1][0]) < 1e-4
        assert abs(vels[-1][1]) < 1e-4
    finally:
        sim.disconnect()


@pytest.mark.parametrize('eff_mode', ['torque', 'admittance'])
def test_effort_modes_with_gravity_compensation(tmp_path: Path, eff_mode: str) -> None:
    """Zero effort holds with gravity compensation; positive effort moves joint."""
    arm_path = _write_arm(tmp_path)
    sim = PhysicsSimulationMujoco(timestep=1.0 / 240.0, use_gui=False)
    try:
        opts = {
            'effort_command_mode': eff_mode,
            'effort_gravity_compensation': True,
        }
        arm_id = sim.add_body('arm', arm_path, fix_base=True, agent=True, options=opts)
        sim.build()

        # Zero commanded torque + gravity compensation should hold near 0.
        for _ in range(120):
            sim.set_body_joints_control_command(arm_id, [0], [0.0], 'joint_eff')
            sim.step()
        pos_hold = sim.get_body_joints(arm_id, [0])
        assert abs(pos_hold[0]) < 0.05

        # Positive commanded torque should move joint1 in the positive direction.
        for _ in range(120):
            sim.set_body_joints_control_command(arm_id, [0], [4.0], 'joint_eff')
            sim.step()
        pos_moved = sim.get_body_joints(arm_id, [0])
        assert pos_moved[0] > 0.15
    finally:
        sim.disconnect()


def test_motor_params_and_group_overrides_applied(tmp_path: Path) -> None:
    """Explicit motor_params and joint_groups overrides configure MuJoCo actuators."""
    arm_path = _write_arm(tmp_path)
    sim = PhysicsSimulationMujoco(timestep=1.0 / 240.0, use_gui=False)
    try:
        opts = {
            'joint_groups': {'arm': [0], 'gripper': [1, 2]},
            'motor_params': {
                'kp': 120.0,
                'kv': 12.0,
                'damping': 2.5,
                'effort_limit': 8.0,
                'group_overrides': {
                    'gripper': {
                        'kp': 60.0,
                        'kv': 6.0,
                        'damping': 0.75,
                        'effort_limit': 3.5,
                    },
                },
            },
        }
        arm_id = sim.add_body('arm', arm_path, fix_base=True, agent=True, options=opts)
        sim.build()

        sim.set_body_joints_control_command(arm_id, [0, 1], [0.2, 0.02], 'joint_pos')
        ctrl = sim._body_controls[arm_id]
        model = sim._model
        assert model is not None

        arm_aid = ctrl.joints[0].mj_actuator_id
        grip_aid = ctrl.joints[1].mj_actuator_id
        assert model.dof_damping[ctrl.joints[0].dof_adr] == pytest.approx(2.5)
        assert model.dof_damping[ctrl.joints[1].dof_adr] == pytest.approx(0.75)
        assert model.actuator_gainprm[arm_aid, 0] == pytest.approx(120.0)
        assert model.actuator_biasprm[arm_aid, 2] == pytest.approx(-12.0)
        assert model.actuator_forcerange[arm_aid, 1] == pytest.approx(8.0)
        assert model.actuator_gainprm[grip_aid, 0] == pytest.approx(60.0)
        assert model.actuator_biasprm[grip_aid, 2] == pytest.approx(-6.0)
        assert model.actuator_forcerange[grip_aid, 1] == pytest.approx(3.5)
    finally:
        sim.disconnect()


def test_subset_joint_teleport_and_stop_preserve_unrelated_refs(tmp_path: Path) -> None:
    """Teleporting or stopping one joint group keeps unrelated joint refs active."""
    arm_path = _write_arm(tmp_path)
    sim = PhysicsSimulationMujoco(timestep=1.0 / 240.0, use_gui=False)
    try:
        opts = {
            'effort_command_mode': 'admittance',
            'effort_gravity_compensation': True,
        }
        arm_id = sim.add_body('arm', arm_path, fix_base=True, agent=True, options=opts)
        sim.build()

        # Start admittance control on joint 0, then teleport and stop only joint 1.
        sim.set_body_joints_control_command(arm_id, [0], [4.0], 'joint_eff')
        for _ in range(10):
            sim.step()
        ctrl = sim._body_controls[arm_id]
        assert 0 in ctrl.effort_targets
        assert 0 in ctrl.admittance_refs

        sim.set_body_joints(arm_id, [1], [0.02])
        assert 0 in ctrl.effort_targets
        assert 0 in ctrl.admittance_refs
        assert 1 not in ctrl.effort_targets

        sim.set_body_joints_control_command(arm_id, [1], None, 'joint_vel')
        assert 0 in ctrl.effort_targets
        assert 0 in ctrl.admittance_refs

        pos_before = sim.get_body_joints(arm_id, [0])[0]
        for _ in range(60):
            sim.step()
        assert sim.get_body_joints(arm_id, [0])[0] > pos_before + 0.05
    finally:
        sim.disconnect()


def test_admittance_mode_advances_across_catchup_steps(tmp_path: Path) -> None:
    """Admittance reference advances on every physics step during catch-up stepping."""
    arm_path = _write_arm(tmp_path)
    dt = 1.0 / 240.0
    opts = {
        'effort_command_mode': 'admittance',
        'effort_gravity_compensation': True,
    }

    def run_arm(steps_per_cmd: int) -> float:
        sim = PhysicsSimulationMujoco(timestep=dt, use_gui=False)
        try:
            arm_id = sim.add_body('arm', arm_path, fix_base=True, agent=True, options=opts)
            sim.build()
            n_cmds = 120 // steps_per_cmd
            for _ in range(n_cmds):
                sim.set_body_joints_control_command(arm_id, [0], [4.0], 'joint_eff')
                for _ in range(steps_per_cmd):
                    sim.step()
            return sim.get_body_joints(arm_id, [0])[0]
        finally:
            sim.disconnect()

    pos_1x = run_arm(1)
    pos_4x = run_arm(4)
    assert pos_1x > 0.15
    assert pos_4x == pytest.approx(pos_1x, abs=1e-5)
