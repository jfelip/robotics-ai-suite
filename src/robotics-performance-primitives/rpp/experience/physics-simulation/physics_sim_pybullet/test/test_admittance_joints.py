# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Admittance joint model for effort commands on the PyBullet provider."""

import numpy as np
import pybullet as p
from physics_sim_pybullet.PhysicsSimulationPyBullet import (
    _admittance_force_limits,
    _admittance_params,
    _admittance_step,
    ADMITTANCE_DEFAULTS,
    PhysicsSimulationPyBullet,
)
import pytest

TIMESTEP = 1.0 / 240.0
GRAVITY_TORQUE = 0.5 * 9.81 * 0.25

# A light link on a horizontal axis: gravity loads the joint, and the link
# inertia is small like the FR3 wrist.
PENDULUM_URDF = """<robot name="pendulum">
  <link name="base">
    <inertial><mass value="1.0"/>
      <inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial>
  </link>
  <link name="arm">
    <inertial><origin xyz="0.25 0 0"/><mass value="0.5"/>
      <inertia ixx="0.0001" iyy="0.0001" izz="0.0001" ixy="0" ixz="0" iyz="0"/></inertial>
  </link>
  <joint name="hinge" type="revolute">
    <parent link="base"/><child link="arm"/><axis xyz="0 1 0"/>
    <limit lower="-2" upper="2" effort="10" velocity="5"/>
  </joint>
</robot>
"""


@pytest.fixture
def sim():
    simulation = PhysicsSimulationPyBullet(TIMESTEP, False, 1)
    yield simulation
    simulation.disconnect()


def add_pendulum(sim, tmp_path, **options):
    path = tmp_path / 'pendulum.urdf'
    path.write_text(PENDULUM_URDF, encoding='utf-8')
    opts = {'effort_command_mode': 'admittance', 'effort_gravity_compensation': True, **options}
    return sim.add_body('pendulum', str(path), fix_base=True, agent=True, options=opts)


def joint_state(sim, body):
    sim.update_body_states()
    state = sim.body_joint_states[body]
    return state['pos'][0], state['vel'][0], state['eff'][0]


def test_step_integrates_torque_through_inertia():
    q_ref, qd_ref = _admittance_step(
        q=np.zeros(1), dq=np.zeros(1), q_ref=np.zeros(1), qd_ref=np.zeros(1),
        tau=np.array([2.0]),
        inertia=np.array([0.5]), dt=0.01, lead=1.0, lower=np.array([-np.inf]),
        upper=np.array([np.inf]), vel_limit=np.array([np.inf]))
    np.testing.assert_allclose(qd_ref, [0.04])
    np.testing.assert_allclose(q_ref, [0.0004])


def test_step_bounds_the_lead_without_wind_up():
    q_ref, qd_ref = _admittance_step(
        q=np.zeros(1), dq=np.zeros(1), q_ref=np.array([0.1]), qd_ref=np.array([5.0]),
        tau=np.array([10.0]),
        inertia=np.array([0.1]), dt=0.01, lead=0.1, lower=np.array([-np.inf]),
        upper=np.array([np.inf]), vel_limit=np.array([np.inf]))
    # The reference is pinned at the lead, so it keeps no velocity.
    np.testing.assert_allclose(q_ref, [0.1])
    np.testing.assert_allclose(qd_ref, [0.0])


def test_step_respects_joint_and_velocity_limits():
    q_ref, qd_ref = _admittance_step(
        q=np.array([0.95]), dq=np.zeros(1), q_ref=np.array([0.95]), qd_ref=np.zeros(1),
        tau=np.array([100.0]),
        inertia=np.array([0.1]), dt=0.01, lead=1.0, lower=np.array([-1.0]),
        upper=np.array([1.0]), vel_limit=np.array([2.0]))
    np.testing.assert_allclose(q_ref, [0.97])
    np.testing.assert_allclose(qd_ref, [2.0])
    q_ref, qd_ref = _admittance_step(
        q=np.array([0.99]), dq=np.array([2.0]), q_ref=np.array([0.99]), qd_ref=np.array([2.0]),
        tau=np.array([0.0]),
        inertia=np.array([0.1]), dt=0.01, lead=1.0, lower=np.array([-1.0]),
        upper=np.array([1.0]), vel_limit=np.array([2.0]))
    np.testing.assert_allclose(q_ref, [1.0])
    np.testing.assert_allclose(qd_ref, [1.0])


def test_feedback_holds_a_blocked_lead_at_the_torque_and_releases_it():
    omega, inertia, tau = ADMITTANCE_DEFAULTS['feedback_frequency'], 0.1, 1.0
    q_ref, qd_ref = np.zeros(1), np.zeros(1)

    def step(torque):
        return _admittance_step(
            q=np.zeros(1), dq=np.zeros(1), q_ref=q_ref, qd_ref=qd_ref,
            tau=np.array([torque]), inertia=np.array([inertia]), dt=TIMESTEP, lead=1.0,
            lower=np.array([-np.inf]), upper=np.array([np.inf]),
            vel_limit=np.array([np.inf]), omega=omega)

    for _ in range(240):
        q_ref, qd_ref = step(tau)
    np.testing.assert_allclose(q_ref, [tau / (omega ** 2 * inertia)], rtol=1e-3)
    for _ in range(int(10.0 / omega / TIMESTEP)):  # 10 time constants
        q_ref, qd_ref = step(0.0)
    assert abs(q_ref[0]) < 0.01 * tau / (omega ** 2 * inertia)


def test_force_limits_follow_the_command_up_to_the_effort_limit():
    caps = _admittance_force_limits(np.array([5.0, -50.0]), np.array([-2.0, 30.0]),
                                    np.array([87.0, 87.0]), 0.1)
    np.testing.assert_allclose(caps, [5.0 + 2.0 + 8.7, 87.0])


def test_params_reject_unknown_options():
    assert _admittance_params({}) == ADMITTANCE_DEFAULTS
    assert _admittance_params({'admittance': {'armature': 0.2}})['armature'] == 0.2
    with pytest.raises(ValueError):
        _admittance_params({'admittance': {'armatur': 0.2}})


def test_unknown_effort_mode_is_rejected(sim, tmp_path):
    body = add_pendulum(sim, tmp_path, effort_command_mode='spring')
    with pytest.raises(ValueError):
        sim.set_body_joints_control_command(body, [0], [0.0], 'joint_eff')


def test_zero_torque_holds_against_gravity(sim, tmp_path):
    body = add_pendulum(sim, tmp_path)
    for _ in range(240):
        sim.set_body_joints_control_command(body, [0], [0.0], 'joint_eff')
        sim.step()
    q, dq, effort = joint_state(sim, body)
    assert abs(q) < 1e-3
    assert abs(dq) < 1e-3
    # The reported effort is the motor torque, which carries gravity.
    assert effort == pytest.approx(-GRAVITY_TORQUE, abs=0.1)


def test_impedance_on_a_light_joint_settles(sim, tmp_path):
    body = add_pendulum(sim, tmp_path)
    goal, kp, kd = 0.5, 20.0, 5.0
    history = []
    for _ in range(int(3.0 / TIMESTEP)):
        q, dq, _ = joint_state(sim, body)
        sim.set_body_joints_control_command(body, [0], [kp * (goal - q) - kd * dq], 'joint_eff')
        sim.step()
        history.append(q)
    tail = np.array(history[-120:])
    assert np.mean(tail) == pytest.approx(goal, abs=5e-3)
    assert np.ptp(tail) < 1e-3


def test_other_commands_reset_the_reference(sim, tmp_path):
    body = add_pendulum(sim, tmp_path)
    for _ in range(10):
        sim.set_body_joints_control_command(body, [0], [1.0], 'joint_eff')
        sim.step()
    assert sim._admittance_refs[body]
    sim.set_body_joints_control_command(body, [0], [0.0], 'joint_pos')
    assert not sim._admittance_refs[body]


# The pendulum with a ball at its tip, which can press on a box below it.
PRESS_URDF = PENDULUM_URDF.replace(
    '<inertia ixx="0.0001" iyy="0.0001" izz="0.0001" ixy="0" ixz="0" iyz="0"/></inertial>',
    '<inertia ixx="0.0001" iyy="0.0001" izz="0.0001" ixy="0" ixz="0" iyz="0"/></inertial>'
    '<collision><origin xyz="0.25 0 0"/><geometry><sphere radius="0.02"/></geometry>'
    '</collision>')


def contact_force(sim, box):
    return sum(c[9] for c in p.getContactPoints(bodyA=box, physicsClientId=sim.sim_id))


def press_and_release(sim, tmp_path, press, **admittance):
    """Contact force on a box after pressing it for 1 s, and 0.5 s after release."""
    path = tmp_path / 'press.urdf'
    path.write_text(PRESS_URDF, encoding='utf-8')
    body = sim.add_body('press', str(path), fix_base=True, agent=True, options={
        'effort_command_mode': 'admittance', 'effort_gravity_compensation': True,
        'admittance': admittance})
    # A positive angle lowers the tip; the box top is 0.1 m below the hinge.
    shape = p.createCollisionShape(p.GEOM_BOX, halfExtents=[0.1, 0.1, 0.05],
                                   physicsClientId=sim.sim_id)
    box = p.createMultiBody(baseMass=0.0, baseCollisionShapeIndex=shape,
                            basePosition=[0.25, 0.0, -0.15], physicsClientId=sim.sim_id)
    for _ in range(240):
        sim.set_body_joints_control_command(body, [0], [press], 'joint_eff')
        sim.step()
    pressing = contact_force(sim, box)
    for _ in range(120):
        sim.set_body_joints_control_command(body, [0], [0.0], 'joint_eff')
        sim.step()
    return pressing, contact_force(sim, box)


def test_a_released_press_leaves_no_motor_push(sim, tmp_path):
    press = 2.0  # Nm, about 8 N at the tip of a gravity-compensated joint
    pressing, released = press_and_release(sim, tmp_path, press)
    assert pressing > 0.5 * press / 0.25
    # A gravity-compensated torque joint lifts off; at most the link's own
    # weight may rest on the box, and no motor push may remain.
    assert released <= GRAVITY_TORQUE / 0.25 + 0.5
