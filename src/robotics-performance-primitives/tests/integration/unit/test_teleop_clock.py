# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Waypoint budgets count simulation time, so the same motion is judged the same on any host."""

import time

import numpy as np
import pytest

from harness.teleop import TeleopDriver, TeleopGains

FAR = np.array([10.0, 0.0, 0.0])  # never reached: the driver streams for its whole budget
IDENTITY = np.array([0.0, 0.0, 0.0, 1.0])


def fake_driver(sim_rate):
    """A driver whose TF stamps advance at sim_rate simulation seconds per wall second."""
    driver = TeleopDriver.__new__(TeleopDriver)
    driver.gains = TeleopGains(rate_hz=100.0)
    driver._marker_publisher = None
    driver._marker_horizon_s = 0.5
    driver._last_marker = 0.0
    wall0 = time.monotonic()
    driver.ee_pose_stamped = lambda: (
        10.0 + sim_rate * (time.monotonic() - wall0), np.zeros(3), IDENTITY)
    driver.ee_pose = lambda: (np.zeros(3), IDENTITY)
    driver._publish = lambda linear, angular: None
    return driver


@pytest.mark.parametrize('sim_rate', [0.5, 1.0, 2.0])
def test_budget_is_simulation_time_at_any_speed(sim_rate):
    driver = fake_driver(sim_rate)
    wall_start = time.monotonic()
    run = driver.run(FAR, IDENTITY, 'blocked', 0.01, 0.01, budget_s=0.5, stop=False)
    wall = time.monotonic() - wall_start
    assert not run.wall_guard
    assert run.sim_elapsed == pytest.approx(0.5, abs=0.05)
    assert wall == pytest.approx(0.5 / sim_rate, abs=0.15)


def test_a_paused_simulator_is_cut_short_by_the_wall_guard():
    driver = fake_driver(0.0)
    run = driver.run(FAR, IDENTITY, 'blocked', 0.01, 0.01, budget_s=0.05, stop=False)
    assert run.wall_guard
    assert run.sim_elapsed == pytest.approx(0.0, abs=1e-9)
