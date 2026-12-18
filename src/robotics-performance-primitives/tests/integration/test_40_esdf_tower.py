# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""A block tower that only the ESDF shows PEG: reach around it, never through it.

The tower is spawned at runtime. The simulator's static colliders take only the
scene's static bodies, so PEG knows the tower through the ESDF alone.
"""

import time

import numpy as np
import pytest

from harness import config as suite_config
from harness.scenario import MIN_DISTANCE

pytestmark = pytest.mark.live

PLANS = suite_config.load()['scenarios']
SCENARIOS = PLANS['tower_scenarios']
IDENTITY = np.array([0.0, 0.0, 0.0, 1.0])


def tower_box(tower, margin=0.0):
    """Base-frame axis box of the tower: (low, high)."""
    half = tower['block_size_m'] / 2.0 + margin
    base = np.asarray(tower['base_position'], float)
    height = tower['block_size_m'] * tower['blocks']
    return base + [-half, -half, 0.0], base + [half, half, height + margin]


def point_to_box(point, low, high):
    """Distance from a point to an axis box (0 inside)."""
    return float(np.linalg.norm(np.maximum(np.maximum(low - point, 0.0), point - high)))


def spawn_tower(session, tower):
    """Stack the blocks and record their settled world poses."""
    size = tower['block_size_m']
    base = np.asarray(tower['base_position'], float)
    for level in range(tower['blocks']):
        name = f"{tower['name_prefix']}_{level}"
        world = session.sim.to_world((base + [0.0, 0.0, size * (level + 0.5) + 0.001],
                                      IDENTITY))
        session.spawned[name] = session.sim.add_body(name, tower['urdf'], world[0], world[1])
    time.sleep(session.limits['esdf_tower']['settle_s'])
    sample = session.sim.state()
    return {name: session.sim.object_pose(name, sample=sample) for name in session.spawned}


@pytest.mark.parametrize('scenario', SCENARIOS, ids=[s['name'] for s in SCENARIOS])
def test_tower_scenario(clean, evidence, scenario):
    session = clean
    limits = session.limits['esdf_tower']
    tower = PLANS['tower']
    session.select_mode(scenario['mode'])
    session.park(scenario.get('park', []))
    voxel = 0.02
    low, high = tower_box(tower, voxel)
    evidence.note('ESDF voxels in the tower box before', session.esdf.occupied(low, high))

    settled = spawn_tower(session, tower)
    start = time.monotonic()
    detected = session.ros.wait_for(
        lambda: session.esdf.occupied(low, high) >= limits['detect_min_voxels'],
        limits['detect_timeout_s'] + limits['settle_s'])
    evidence.check('ESDF shows the tower', bool(detected), session.esdf.occupied(low, high),
                   f">= {limits['detect_min_voxels']} voxels",
                   details={'waited_s': time.monotonic() - start})

    anchors = {'base': (np.zeros(3), IDENTITY), 'home': session.home,
               'tower': (np.asarray(tower['base_position'], float), IDENTITY)}
    run_start = time.monotonic()
    runs = session.runner.run(evidence, scenario, anchors)
    esdf_links = sorted({r.robot_link for r in
                         session.peg.engaged(run_start, time.monotonic(), ['esdf'])})
    evidence.note('ESDF-engaged robot links', esdf_links)
    wanted = scenario.get('constrained_link', 'd405')
    evidence.check(f'{wanted} is constrained by the ESDF',
                   any(wanted in link for link in esdf_links), esdf_links, wanted)

    sample = session.sim.state()
    drift = max(float(np.linalg.norm(session.sim.object_pose(name, sample=sample)[0] - pose[0]))
                for name, pose in settled.items())
    evidence.at_most('tower block drift', drift, limits['block_drift_max_m'])
    box_low, box_high = tower_box(tower)
    clearance = MIN_DISTANCE['esdf'] - limits['surface_distance_margin_m']
    for index, run in enumerate(runs):
        if run.expect != 'blocked':
            continue
        nearest = min(point_to_box(sample[1], box_low, box_high) for sample in run.samples)
        evidence.at_least(f'waypoint {index} end-effector clearance to the tower', nearest,
                          clearance)

    for name, body_id in list(session.spawned.items()):
        session.sim.remove_body(body_id)
        del session.spawned[name]
    start = time.monotonic()
    cleared = session.ros.wait_for(
        lambda: session.esdf.occupied(low, high) < limits['detect_min_voxels'],
        limits['clear_timeout_s'])
    evidence.check('ESDF clears after the tower is removed', bool(cleared),
                   session.esdf.occupied(low, high), f"< {limits['detect_min_voxels']} voxels",
                   details={'waited_s': time.monotonic() - start,
                            'end_effector': session.driver.ee_pose()[0].round(3).tolist()})
    assert not evidence.failures, evidence.summary()
