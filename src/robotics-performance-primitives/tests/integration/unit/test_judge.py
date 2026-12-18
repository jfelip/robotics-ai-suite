# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""The per-waypoint verdict on synthetic recordings."""

import numpy as np
import pytest

from harness import config
from harness.evidence import Evidence
from harness.peg import Influence
from harness.scenario import ee_speed_max, judge_waypoint
from harness.sim import Contact, StateSample
from harness.teleop import WaypointRun

IDENTITY = np.array([0.0, 0.0, 0.0, 1.0])
CONSTRAINT = {'types': ['collision'], 'obstacle': 'table'}


@pytest.fixture(scope='module')
def limits():
    loaded = config.load()['thresholds']
    return loaded['peg'], loaded['teleop']


def blocked_run():
    t = np.linspace(0.0, 6.0, 601)
    samples = [(s, np.array([0.42, 0.0, max(0.15 - 0.1 * s, 0.03)]), IDENTITY) for s in t]
    return WaypointRun(start=0.0, end=6.2, target_position=np.array([0.42, 0.0, -0.05]),
                       target_orientation=IDENTITY, expect='blocked', samples=samples,
                       stream_end=6.0)


def clean_data(contacts=(), solve_p99='0.4', solve_mean='0.2', output_jump=False,
               inactive=False, output_hz='999.0', env_distance='0.021'):
    diagnostics = [(s, {'active': 'false' if inactive and s == 3.0 else 'true',
                        'solve_ms_p99': solve_p99, 'solve_ms_mean': solve_mean,
                        'output_freq_hz_mean': output_hz,
                        'min_collision_distance': env_distance,
                        'min_env_distance': env_distance,
                        'min_self_distance': '0.045',
                        'min_esdf_distance': 'inf'}) for s in range(7)]
    output = [(s, np.full(7, 0.0005)) for s in np.linspace(0.0, 6.0, 6001)]
    if output_jump:
        output[3000] = (output[3000][0], np.full(7, 0.5))
    t = np.linspace(0.0, 6.0, 1441)
    joints = [(s, np.zeros(7), np.full(7, 0.1 * np.sin(s))) for s in t]
    return {'states': [(1.0, StateSample({}, list(contacts)))],
            'influences': [(2.0, [Influence('collision', 'panda_umi_table', 'fingertip',
                                            0.021, True)])],
            'diagnostics': diagnostics, 'output': output, 'joints': joints}


def judge(data, limits, waypoint=None):
    evidence = Evidence('synthetic')
    judge_waypoint(evidence, 'table_blocked[1] blocked',
                   waypoint or {'expect': 'blocked'}, CONSTRAINT, blocked_run(), data,
                   limits[0], limits[1], 'panda_umi')
    return {c['name'].split('] blocked ')[-1]: c['ok'] for c in evidence.checks}


def test_a_clean_blocked_waypoint_passes(limits):
    checks = judge(clean_data(), limits)
    assert all(checks.values()), checks
    assert 'reached' not in checks and 'held output std' in checks


@pytest.mark.parametrize('data, failing', [
    (dict(contacts=[Contact('panda_umi', 'fingertip', 'panda_umi', 'panda_umi_table', 3.0)]),
     'no collision'),
    (dict(solve_p99='3.5'), 'solve_ms p99'),
    (dict(solve_mean='3.5'), 'solve_ms mean'),
    (dict(inactive=True), 'PEG stayed active'),
    (dict(env_distance='0.005'), 'min collision distance'),
])
def test_each_fault_fails_its_check(limits, data, failing):
    checks = judge(clean_data(**data), limits)
    assert not checks[failing]
    assert sum(not ok for ok in checks.values()) <= 2, checks


def test_a_peg_output_step_is_reported_not_judged(limits):
    evidence = Evidence('synthetic')
    judge_waypoint(evidence, 'w', {'expect': 'blocked'}, CONSTRAINT, blocked_run(),
                   clean_data(output_jump=True), limits[0], limits[1], 'panda_umi')
    assert evidence.notes['w PEG output step'] == pytest.approx(0.4995)
    assert not any('output step' in c['name'] for c in evidence.checks)


def test_limits_peg_does_not_report_are_not_checked_for_engagement(limits):
    evidence = Evidence('synthetic')
    judge_waypoint(evidence, 'w', {'expect': 'blocked'},
                   {'types': ['joint_limit', 'workspace'], 'obstacle': ''}, blocked_run(),
                   clean_data(), limits[0], limits[1], 'panda_umi')
    assert 'w engagement' in evidence.notes
    assert not any('engaged' in c['name'] for c in evidence.checks)


def test_a_blocked_waypoint_without_engagement_fails(limits):
    data = clean_data()
    data['influences'] = [(2.0, [Influence('collision', 'back_yn', 'link6', 0.04, True)])]
    assert not judge(data, limits)['constraint engaged']


def test_end_effector_speed_ignores_transform_jitter():
    rng = np.random.default_rng(3)
    stamps = np.cumsum(rng.choice([0.004, 0.012], size=300))  # irregular TF stamps
    samples = [(s, np.array([0.1 * s, 0.0, 0.3]), IDENTITY, s) for s in stamps]
    run = WaypointRun(start=0.0, end=1.0, target_position=np.zeros(3),
                      target_orientation=IDENTITY, expect='reach', samples=samples)
    assert ee_speed_max(run) == pytest.approx(0.1, rel=1e-6)
    jumped = list(samples)
    jumped[150] = (jumped[150][0], jumped[150][1] + [0.02, 0.0, 0.0], IDENTITY, jumped[150][3])
    assert ee_speed_max(WaypointRun(0.0, 1.0, np.zeros(3), IDENTITY, 'reach',
                                    samples=jumped)) > 0.3


@pytest.mark.parametrize('kind, value', [('solve_p99', '2.5'), ('solve_mean', '2.5')])
def test_a_solve_time_between_the_limits_warns_and_passes(limits, kind, value):
    evidence = Evidence('synthetic')
    judge_waypoint(evidence, 'w', {'expect': 'blocked'}, CONSTRAINT, blocked_run(),
                   clean_data(**{kind: value}), limits[0], limits[1], 'panda_umi')
    name = 'w solve_ms ' + ('p99' if kind == 'solve_p99' else 'mean')
    verdicts = {c['name']: c['verdict'] for c in evidence.checks}
    assert verdicts[name] == 'warn'
    assert not evidence.failures
    assert any(c['name'] == name and c.get('reason') for c in evidence.warnings)
    assert any(name in line and 'exceeded' in line for line in evidence.warning_lines())


def test_a_slow_output_in_a_blocked_hold_warns_and_does_not_fail(limits):
    evidence = Evidence('synthetic')
    judge_waypoint(evidence, 'w', {'expect': 'blocked'}, CONSTRAINT, blocked_run(),
                   clean_data(output_hz='600.0'), limits[0], limits[1], 'panda_umi')
    verdicts = {c['name']: c['verdict'] for c in evidence.checks}
    assert verdicts['w output rate'] == 'warn'
    assert not evidence.failures


def test_a_moderately_slow_output_in_a_reach_warns_with_reason_and_passes(limits):
    from harness.teleop import WaypointRun as Run
    reach = Run(start=0.0, end=6.2, target_position=np.array([0.42, 0.0, -0.05]),
                target_orientation=IDENTITY, expect='reach', samples=blocked_run().samples,
                stream_end=6.0, reached_at=2.0, final_error_m=0.001, final_error_rad=0.0)
    evidence = Evidence('synthetic')
    judge_waypoint(evidence, 'w', {'expect': 'reach'}, CONSTRAINT, reach,
                   clean_data(output_hz='750.0'), limits[0], limits[1], 'panda_umi')
    verdicts = {c['name']: c['verdict'] for c in evidence.checks}
    assert verdicts['w output rate'] == 'warn'
    assert not evidence.failures
    assert any('output rate' in line and '950.0 Hz' in line for line in evidence.warning_lines())


def test_a_very_slow_output_in_a_reach_fails(limits):
    from harness.teleop import WaypointRun as Run
    reach = Run(start=0.0, end=6.2, target_position=np.array([0.42, 0.0, -0.05]),
                target_orientation=IDENTITY, expect='reach', samples=blocked_run().samples,
                stream_end=6.0, reached_at=2.0, final_error_m=0.001, final_error_rad=0.0)
    evidence = Evidence('synthetic')
    judge_waypoint(evidence, 'w', {'expect': 'reach'}, CONSTRAINT, reach,
                   clean_data(output_hz='500.0'), limits[0], limits[1], 'panda_umi')
    assert not {c['name']: c['ok'] for c in evidence.checks}['w output rate']
