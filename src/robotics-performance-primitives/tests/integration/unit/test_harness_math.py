# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Geometry, metrics and the teleop control law of the harness."""

import numpy as np
import pytest

from harness import geometry as g
from harness import metrics
from harness.teleop import TeleopGains, first_reached, saturate, time_budget, twist_command

IDENTITY = np.array([0.0, 0.0, 0.0, 1.0])


def test_rpy_quaternion_and_matrix_agree():
    q = g.quat_from_rpy(0.0, 0.0, np.pi / 2)
    np.testing.assert_allclose(g.quat_to_matrix(q) @ [1.0, 0.0, 0.0], [0.0, 1.0, 0.0],
                               atol=1e-12)
    assert g.angle_between(IDENTITY, q) == pytest.approx(np.pi / 2)


def test_compose_and_inverse_round_trip():
    a = (np.array([0.1, -0.2, 0.3]), g.quat_from_rpy(0.2, -0.4, 1.1))
    b = (np.array([0.5, 0.0, -0.1]), g.quat_from_rpy(-0.3, 0.1, 0.2))
    back = g.relative(a, g.compose(a, b))
    np.testing.assert_allclose(back[0], b[0], atol=1e-12)
    assert g.angle_between(back[1], b[1]) < 1e-9


def test_rate_stats_of_regular_and_empty_streams():
    stats = metrics.rate_stats(np.arange(0.0, 1.0, 0.01))
    assert stats['mean_hz'] == pytest.approx(100.0)
    assert stats['interval_std'] < 1e-9
    assert metrics.rate_stats([1.0])['mean_hz'] == 0.0


def test_derivative_skips_repeated_stamps():
    t = np.array([0.0, 0.1, 0.1, 0.2, 0.3])
    x = np.array([0.0, 1.0, 1.0, 2.0, 3.0])
    np.testing.assert_allclose(metrics.derivative(t, x), [10.0] * 4)


def test_sign_changes_ignore_the_deadband():
    assert metrics.sign_changes([0.1, -0.1, 0.1], 0.01) == 2
    assert metrics.sign_changes([0.1, 0.001, -0.001, 0.1], 0.01) == 0


def test_settle_time_is_the_last_entry_into_the_band():
    t = np.arange(5.0)
    assert metrics.settle_time(t, [1.0, 0.0, 1.0, 0.0, 0.0], 0.1) == 3.0
    assert metrics.settle_time(t, [0.0, 0.0, 0.0, 0.0, 1.0], 0.1) is None


def test_twist_is_saturated_and_points_at_the_target():
    gains = TeleopGains(max_linear_speed=0.1, max_angular_speed=0.2)
    linear, angular = twist_command(np.zeros(3), IDENTITY, np.array([1.0, 0.0, 0.0]),
                                    g.quat_from_rpy(0.0, 0.0, 1.0), gains)
    np.testing.assert_allclose(linear, [0.1, 0.0, 0.0])
    np.testing.assert_allclose(angular, [0.0, 0.0, 0.2], atol=1e-12)


def test_small_errors_are_proportional():
    gains = TeleopGains(linear_gain=2.0)
    linear, _ = twist_command(np.zeros(3), IDENTITY, np.array([0.0, 0.01, 0.0]), IDENTITY,
                              gains)
    np.testing.assert_allclose(linear, [0.0, 0.02, 0.0])
    np.testing.assert_allclose(saturate(np.array([3.0, 4.0]), 10.0), [3.0, 4.0])


def test_time_budget_of_reach_and_blocked_waypoints():
    gains = TeleopGains(max_linear_speed=0.1, max_angular_speed=0.5, settle_s=3.0,
                        blocked_hold_s=6.0)
    assert time_budget(0.5, 0.0, 'reach', gains) == pytest.approx(13.0)
    assert time_budget(0.0, 1.0, 'reach', gains) == pytest.approx(7.0)
    assert time_budget(5.0, 0.0, 'blocked', gains) == 6.0


def test_first_reached_needs_both_tolerances():
    target = np.array([1.0, 0.0, 0.0])
    tilted = g.quat_from_rpy(0.1, 0.0, 0.0)
    samples = [(0.0, np.zeros(3), IDENTITY), (1.0, target, tilted), (2.0, target, IDENTITY)]
    assert first_reached(samples, target, IDENTITY, 0.01, 0.05) == 2.0
    assert first_reached(samples[:2], target, IDENTITY, 0.01, 0.05) is None
    stamped = [sample + (100.0 + sample[0],) for sample in samples]  # the driver's TF stamp
    assert first_reached(stamped, target, IDENTITY, 0.01, 0.05) == 2.0
