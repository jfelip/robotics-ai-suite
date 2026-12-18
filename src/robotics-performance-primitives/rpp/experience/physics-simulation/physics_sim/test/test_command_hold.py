# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Unit tests for the core CommandHoldPolicy idle and timeout behavior."""

from physics_sim_py.command_hold import CommandHoldPolicy


def test_before_first_command_holds_initial_pose_only_when_enabled():
    policy = CommandHoldPolicy(hold_on_timeout=True)
    reads = []

    assert policy.resolve_idle_command(
        body_id=1,
        group_key='arm',
        has_received_cmd=False,
        hold_initial_pose=False,
        joint_indices=[0, 2],
        initial_positions=[0.1, 0.2, 0.3],
        read_current_positions=lambda: reads.append(1) or [0.9, 0.8],
    ) is None
    assert reads == []

    held = policy.resolve_idle_command(
        body_id=1,
        group_key='arm',
        has_received_cmd=False,
        hold_initial_pose=True,
        joint_indices=[0, 2],
        initial_positions=[0.1, 0.2, 0.3],
        read_current_positions=lambda: reads.append(1) or [0.9, 0.8],
    )
    assert held == [0.1, 0.3]
    assert reads == []


def test_timeout_latches_current_position_once_and_clears_on_active_command():
    policy = CommandHoldPolicy(hold_on_timeout=True)
    current = [0.5, -0.25]
    read_count = 0

    def read_pos():
        nonlocal read_count
        read_count += 1
        return list(current)

    first = policy.resolve_idle_command(
        body_id=1,
        group_key='arm',
        has_received_cmd=True,
        hold_initial_pose=False,
        joint_indices=[0, 1],
        initial_positions=None,
        read_current_positions=read_pos,
    )
    assert first == [0.5, -0.25]
    assert read_count == 1

    # Drift during hold does not move the latched target.
    current[0] = 0.7
    second = policy.resolve_idle_command(
        body_id=1,
        group_key='arm',
        has_received_cmd=True,
        hold_initial_pose=False,
        joint_indices=[0, 1],
        initial_positions=None,
        read_current_positions=read_pos,
    )
    assert second == [0.5, -0.25]
    assert read_count == 1

    # Fresh command clears latch so next timeout re-latches at the new pose.
    policy.on_active_command(1, 'arm')
    third = policy.resolve_idle_command(
        body_id=1,
        group_key='arm',
        has_received_cmd=True,
        hold_initial_pose=False,
        joint_indices=[0, 1],
        initial_positions=None,
        read_current_positions=read_pos,
    )
    assert third == [0.7, -0.25]
    assert read_count == 2


def test_disabled_timeout_hold_returns_none_after_command():
    policy = CommandHoldPolicy(hold_on_timeout=False)
    assert policy.resolve_idle_command(
        body_id=1,
        group_key='arm',
        has_received_cmd=True,
        hold_initial_pose=True,
        joint_indices=[0],
        initial_positions=[0.0],
        read_current_positions=lambda: [0.4],
    ) is None


def test_provider_idle_command_takes_precedence():
    policy = CommandHoldPolicy(hold_on_timeout=True)
    assert policy.resolve_idle_command(
        body_id=1,
        group_key='arm',
        has_received_cmd=True,
        hold_initial_pose=True,
        joint_indices=[0, 1],
        initial_positions=[0.0, 0.0],
        read_current_positions=lambda: [0.4, 0.5],
        provider_idle_cmd=[1.0, 2.0],
    ) == [1.0, 2.0]


def test_clear_body_and_clear_all_drop_latched_targets():
    policy = CommandHoldPolicy(hold_on_timeout=True)
    pose_a = [0.1]
    pose_b = [0.2]

    policy.resolve_idle_command(
        body_id=1, group_key='arm', has_received_cmd=True, hold_initial_pose=False,
        joint_indices=[0], initial_positions=None, read_current_positions=lambda: pose_a,
    )
    policy.resolve_idle_command(
        body_id=2, group_key='arm', has_received_cmd=True, hold_initial_pose=False,
        joint_indices=[0], initial_positions=None, read_current_positions=lambda: pose_b,
    )

    pose_a[0] = 0.9
    pose_b[0] = 0.8
    policy.clear_body(1)

    assert policy.resolve_idle_command(
        body_id=1, group_key='arm', has_received_cmd=True, hold_initial_pose=False,
        joint_indices=[0], initial_positions=None, read_current_positions=lambda: pose_a,
    ) == [0.9]
    assert policy.resolve_idle_command(
        body_id=2, group_key='arm', has_received_cmd=True, hold_initial_pose=False,
        joint_indices=[0], initial_positions=None, read_current_positions=lambda: pose_b,
    ) == [0.2]

    policy.clear_all()
    assert policy.resolve_idle_command(
        body_id=2, group_key='arm', has_received_cmd=True, hold_initial_pose=False,
        joint_indices=[0], initial_positions=None, read_current_positions=lambda: pose_b,
    ) == [0.8]


def test_reset_seeds_hold_initial_pose_from_restored_state():
    """After unpause-save at a non-initial pose, reset holds the restored pose."""
    from types import SimpleNamespace
    from physics_sim_py.PhysicsSimulation import PhysicsSimulationROS

    class _FakeSub:
        def __init__(self, indices):
            self.namespace = 'arm'
            self._indices = list(indices)
            self.has_received_cmd = True

        def get_cmd(self):
            return None

        def get_cmd_type(self):
            return 'joint_pos'

        def get_joint_indices(self):
            return self._indices

        def reset(self):
            self.has_received_cmd = False

    class _FakeSim:
        def __init__(self):
            self.body_joint_names = {1: ['j0', 'j1']}
            self.joints = [0.0, 0.0]
            self.saved_joints = None
            self.last_cmd = None

        def save_state(self):
            self.saved_joints = list(self.joints)

        def load_state(self):
            self.joints = list(self.saved_joints)

        def get_body_joints(self, body_id, joint_indices):
            assert body_id == 1
            return [self.joints[i] for i in joint_indices]

        def get_idle_joint_command(self, body_id, joint_indices, initial_positions):
            return None

        def set_body_joints_control_command(self, body_id, joint_indices, cmd, cmd_type):
            self.last_cmd = (body_id, list(joint_indices), list(cmd), cmd_type)

    node = object.__new__(PhysicsSimulationROS)
    node.sim = _FakeSim()
    node.attached_bodies = {}
    node.command_hold = CommandHoldPolicy(hold_on_timeout=True)
    node.body_initial_joint_values = {1: [0.0, 0.0]}
    node.body_hold_initial_pose = {1: True}
    sub = _FakeSub([0, 1])
    node.cmd_subscribers = {1: [sub]}
    node.is_saved = False
    node.is_paused = True
    node.get_logger = lambda: SimpleNamespace(warn=lambda *_args, **_kw: None)

    # Move to a non-initial pose, then unpause() to snapshot it.
    node.sim.joints = [0.6, -0.4]
    node.unpause()
    assert node.is_saved

    # Move elsewhere, then reset() back to the snapshot.
    node.sim.joints = [1.2, 1.3]
    node.reset()
    assert sub.has_received_cmd is False
    assert node.sim.joints == [0.6, -0.4]

    # Next idle control cycle must hold the restored pose, not startup [0.0, 0.0].
    node._apply_joint_commands()
    assert node.sim.last_cmd == (1, [0, 1], [0.6, -0.4], 'joint_pos')
