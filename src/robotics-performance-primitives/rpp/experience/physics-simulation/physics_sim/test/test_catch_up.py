# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""The physics loop repays a lag in whole steps, so it keeps wall time."""

from types import SimpleNamespace

import pytest

from physics_sim_py.PhysicsSimulation import PhysicsSimulationROS

TIMESTEP = 1.0 / 240.0


def steps_behind(lag_seconds, sim_time=10.0):
    """Steps the loop owes when the simulation trails wall time by lag_seconds."""
    loop = SimpleNamespace(timestep=TIMESTEP, sim_time=sim_time)
    wall_start = 1000.0
    now = wall_start + (sim_time - 10.0) + lag_seconds
    with pytest.MonkeyPatch.context() as patch:
        patch.setattr('physics_sim_py.PhysicsSimulation.time.time', lambda: now)
        return PhysicsSimulationROS._steps_behind(loop, wall_start, 10.0)


def test_on_time_or_ahead_owes_no_catch_up():
    assert steps_behind(0.0) == 0
    assert steps_behind(-0.01) == 0


def test_a_lag_of_whole_steps_is_repaid_in_steps():
    assert steps_behind(3 * TIMESTEP) == 3
    assert steps_behind(3.4 * TIMESTEP) == 3
    assert steps_behind(3.6 * TIMESTEP) == 4


def test_one_loop_takes_at_most_the_bounded_steps():
    steps = PhysicsSimulationROS._steps_this_loop
    assert steps(0, 2) == 1
    assert steps(1, 2) == 1
    assert steps(2, 2) == 2
    assert steps(12, 2) == 2
    assert steps(12, 4) == 4
