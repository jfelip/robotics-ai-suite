# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Acceptance tests of the ROS-independent action chunk execution core."""

import math
from pathlib import Path
import sys

import numpy as np
import pytest

_PKG_ROOT = Path(__file__).resolve().parents[1]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

from action_chunk_executor.action_executor import (  # noqa: E402
    ACTION_DIM,
    ActionExecutor,
    rotation_6d_to_matrix,
    rotation_matrix_to_rotvec,
)


IDENTITY_6D = np.array([1.0, 0.0, 0.0, 0.0, 1.0, 0.0])


def action(dx=0.0, dy=0.0, dz=0.0, rot6d=IDENTITY_6D, gripper=0.0):
    """Build one valid action vector."""
    return np.concatenate(([dx, dy, dz], np.asarray(rot6d), [gripper]))


def test_first_two_columns_rotation_identity():
    """The confirmed column convention reconstructs identity exactly."""
    matrix = rotation_6d_to_matrix(IDENTITY_6D)
    np.testing.assert_allclose(matrix, np.eye(3), atol=1e-12)
    np.testing.assert_allclose(rotation_matrix_to_rotvec(matrix), np.zeros(3), atol=1e-12)


def test_first_two_columns_rotation_z_90_degrees():
    """A +90 degree base-frame Z rotation yields +pi/2 around Z."""
    # First two columns of Rz(+90 deg).
    rot6d = np.array([0.0, 1.0, 0.0, -1.0, 0.0, 0.0])
    rotvec = rotation_matrix_to_rotvec(rotation_6d_to_matrix(rot6d))
    np.testing.assert_allclose(rotvec, [0.0, 0.0, math.pi / 2.0], atol=1e-12)


def test_partial_slot_uses_full_nominal_twist_for_remaining_time():
    """Arrival at action 3.75 selects action 3 without scaling its velocity."""
    actions = np.tile(action(dx=0.01), (10, 1))
    executor = ActionExecutor(trajectory_rate_hz=15.0, clock=lambda: 0.25)

    assert executor.new_trajectory(actions, observation_timestamp=0.0)
    command = executor.sample(now=0.25)

    assert command is not None
    assert command.action_index == 3
    assert command.action_phase == pytest.approx(0.75)
    assert command.linear_velocity[0] == pytest.approx(0.15)


def test_reception_timestamp_preserves_full_horizon_after_delayed_inference():
    """Delayed chunks start at reception instead of arriving already exhausted."""
    actions = np.tile(action(dx=0.01), (15, 1))
    executor = ActionExecutor(
        trajectory_rate_hz=15.0,
        clock=lambda: 1.0,
        execution_timestamp_mode="reception",
    )

    assert executor.new_trajectory(actions, observation_timestamp=0.2)
    command = executor.sample(now=1.0)

    assert command is not None
    assert command.action_index == 0
    assert command.action_phase == pytest.approx(0.0)
    assert executor.snapshot(now=1.0).trajectory_position == pytest.approx(0.0)


def test_rotation_is_precompiled_to_angular_velocity():
    """A 15 Hz +90 degree Z delta produces the expected angular velocity."""
    rot6d = np.array([0.0, 1.0, 0.0, -1.0, 0.0, 0.0])
    actions = np.tile(action(rot6d=rot6d), (2, 1))
    executor = ActionExecutor(trajectory_rate_hz=15.0, clock=lambda: 0.0)

    assert executor.new_trajectory(actions, observation_timestamp=0.0)
    command = executor.sample(now=0.0)

    assert command is not None
    assert command.angular_velocity[2] == pytest.approx(15.0 * math.pi / 2.0)


def test_task_space_twist_uses_direct_velocity_values():
    """Direct twist chunks are not interpreted as delta poses."""
    twists = np.array([[0.12, -0.03, 0.04, 0.5, -0.25, 0.1, 0.7]], dtype=np.float64)
    executor = ActionExecutor(
        trajectory_rate_hz=15.0,
        clock=lambda: 0.0,
        action_mode="task_space_twist",
    )

    assert executor.new_trajectory(twists, observation_timestamp=0.0)
    command = executor.sample(now=0.0)

    assert command is not None
    np.testing.assert_allclose(command.linear_velocity, twists[0, :3])
    np.testing.assert_allclose(command.angular_velocity, twists[0, 3:6])
    assert command.gripper == pytest.approx(0.7)


def test_joint_velocity_actions_preserve_arm_velocity_and_gripper():
    """Joint-velocity chunks expose seven arm values without pose conversion."""
    actions = np.array([[0.12, -0.03, 0.04, 0.05, -0.02, 0.01, 0.0, 0.7]])
    executor = ActionExecutor(
        trajectory_rate_hz=15.0,
        clock=lambda: 0.0,
        action_mode="joint_velocity",
    )

    assert executor.action_dimension == 8
    assert executor.new_trajectory(actions, observation_timestamp=0.0)
    command = executor.sample(now=0.0)

    assert command is not None
    np.testing.assert_allclose(command.joint_velocity, actions[0, :7])
    np.testing.assert_allclose(command.linear_velocity, np.zeros(3))
    np.testing.assert_allclose(command.angular_velocity, np.zeros(3))
    assert command.gripper == pytest.approx(0.7)


def test_joint_velocity_marker_deltas_are_retained_per_action():
    """Model-derived Cartesian deltas remain available to marker unrolling."""
    actions = np.array([[0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]])
    marker_deltas = np.array([[0.001, -0.002, 0.003]])
    executor = ActionExecutor(action_mode="joint_velocity", clock=lambda: 0.0)

    assert executor.new_trajectory(
        actions,
        observation_timestamp=0.0,
        marker_linear_deltas=marker_deltas,
    )
    trajectory = executor.snapshot(now=0.0).trajectory
    assert trajectory is not None
    np.testing.assert_allclose(trajectory.marker_linear_deltas, marker_deltas)


def test_stale_and_out_of_order_trajectories_are_ignored():
    """Old inference results cannot overwrite a newer active chunk."""
    actions = np.tile(action(), (5, 1))
    executor = ActionExecutor(trajectory_rate_hz=15.0, clock=lambda: 1.0)

    # Completely stale: 5 / 15 = 0.333 s duration.
    assert not executor.new_trajectory(actions, observation_timestamp=0.0)

    assert executor.new_trajectory(actions, observation_timestamp=0.9)
    assert not executor.new_trajectory(actions, observation_timestamp=0.85)


def test_generation_guard_cannot_clear_newer_trajectory():
    """A stop sequence for generation N cannot erase generation N+1."""
    actions = np.tile(action(), (10, 1))
    executor = ActionExecutor(trajectory_rate_hz=15.0, clock=lambda: 1.0)

    assert executor.new_trajectory(actions, observation_timestamp=0.8)
    generation_1 = executor.current_generation()
    assert executor.new_trajectory(actions, observation_timestamp=0.9)

    assert not executor.clear(expected_generation=generation_1)
    assert executor.snapshot(now=1.0).trajectory is not None


def test_execution_start_position_is_recorded_on_chunk_reception():
    """The expired prefix is separated from actions executed after reception."""
    actions = np.tile(action(), (10, 1))
    executor = ActionExecutor(trajectory_rate_hz=15.0, clock=lambda: 0.25)

    assert executor.new_trajectory(actions, observation_timestamp=0.0)
    before = executor.snapshot(now=0.25)
    assert before.execution_start_position == pytest.approx(3.75)

    executor.sample(now=0.25)
    after = executor.snapshot(now=0.30)
    assert after.execution_start_position == pytest.approx(3.75)


def test_rejects_future_clock_mismatch_and_non_finite_payloads():
    """Malformed time domains and NaN commands fail before reaching control."""
    actions = np.tile(action(), (10, 1))
    executor = ActionExecutor(clock=lambda: 10.0, max_future_timestamp_s=0.05)

    with pytest.raises(ValueError, match="future"):
        executor.new_trajectory(actions, observation_timestamp=10.2)

    invalid = actions.copy()
    invalid[0, 0] = np.nan
    with pytest.raises(ValueError, match="NaN"):
        executor.new_trajectory(invalid, observation_timestamp=10.0)


def test_rejects_degenerate_rotation_and_optional_speed_limit_violation():
    """Invalid 6D rotations and configured Cartesian speed bounds are enforced."""
    bad_rotation = np.tile(action(), (2, 1))
    bad_rotation[0, 3:9] = [1.0, 0.0, 0.0, 2.0, 0.0, 0.0]
    executor = ActionExecutor(clock=lambda: 0.0)
    with pytest.raises(ValueError, match="invalid rotation"):
        executor.new_trajectory(bad_rotation, observation_timestamp=0.0)

    fast = np.tile(action(dx=1.0), (2, 1))
    limited = ActionExecutor(clock=lambda: 0.0, max_linear_speed_mps=1.0)
    with pytest.raises(ValueError, match="linear speed"):
        limited.new_trajectory(fast, observation_timestamp=0.0)


def test_action_dimension_is_stable():
    """Wire-format action dimension remains explicitly documented by the core."""
    assert ACTION_DIM == 10
