# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""PEG under teleop-like waypoints: self-collision, table, poles and workspace limits.

Each scenario streams twists toward scripted waypoints. Reachable ones must be
reached without collision while PEG steps in; unreachable ones must make PEG
engage and hold the arm at the boundary without collision or sudden motion.
"""

import numpy as np
import pytest

from harness import config as suite_config

pytestmark = pytest.mark.live

SCENARIOS = suite_config.load()['scenarios']['peg_scenarios']
IDENTITY = np.array([0.0, 0.0, 0.0, 1.0])


def anchors(session):
    """Anchor poses in the base frame for the waypoints of a scenario."""
    sample = session.sim.state()
    poses = {'base': (np.zeros(3), IDENTITY), 'home': session.home}
    for body in sample.links:
        poses[f'object:{body}'] = session.sim.in_base(session.sim.object_pose(body, sample=sample),
                                                      sample)
    return poses


@pytest.mark.parametrize('scenario', SCENARIOS, ids=[s['name'] for s in SCENARIOS])
def test_peg_scenario(clean, evidence, scenario):
    session = clean
    session.select_mode(scenario['mode'])
    session.park(scenario.get('park', []))
    runs = session.runner.run(evidence, scenario, anchors(session))
    evidence.note('waypoints', [{'expect': r.expect, 'reached': r.reached_at is not None,
                                 'final_error_m': r.final_error_m} for r in runs])
    assert not evidence.failures, evidence.summary()
