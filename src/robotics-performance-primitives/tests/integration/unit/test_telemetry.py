# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""ESDF decoding, track matching, contact filtering and PEG telemetry parsing."""

from types import SimpleNamespace as NS

import numpy as np
import pytest

from harness import peg, perception
from harness.sim import Contact, StateSample, offending_contacts


def grid():
    return perception.Grid(nx=4, ny=3, nz=2, voxel=0.1, origin=np.array([-0.2, 0.0, 0.0]),
                           frame_id='base')


def test_grid_index_is_x_fastest_and_matches_the_centres():
    g = grid()
    assert g.index([-0.15, 0.05, 0.05]) == 0
    assert g.index([-0.05, 0.05, 0.05]) == 1
    assert g.index([-0.15, 0.15, 0.05]) == 4
    assert g.index([-0.15, 0.05, 0.15]) == 12
    assert g.index([0.3, 0.05, 0.05]) is None
    for index in range(24):
        assert g.index(g.centres(np.array([index]))[0]) == index


def test_occupied_voxels_need_observed_unmasked_surface():
    g = grid()
    distances = np.full(24, 0.5, dtype=np.float32)
    flags = np.full(24, perception.OBSERVED, dtype=np.uint8)
    distances[[1, 5, 13]] = -0.01
    flags[13] |= perception.ROBOT_MASK
    assert perception.occupied_in_box(g, distances, flags, [-1, -1, -1], [1, 1, 1]) == 2
    assert perception.occupied_in_box(g, distances, flags, [-0.1, 0.0, 0.0],
                                      [0.0, 0.1, 0.1]) == 1


def test_class_of_scene_bodies():
    assert perception.class_of('apple_1') == 'apple'
    assert perception.class_of('teal_bowl') == 'bowl'
    assert perception.class_of('cup_2') == 'cup'


def track(track_id, name, position, cameras=('back_yn', 'front_yn')):
    return perception.Track(track_id, name, 1, np.asarray(position, float), cameras,
                            tuple(10 for _ in cameras))


def test_tracks_match_the_nearest_object_once():
    objects = {'apple_1': np.array([0.3, 0.15, 0.04]), 'apple_2': np.array([0.55, 0.1, 0.04])}
    tracks = [track(7, 'apple', [0.54, 0.11, 0.05]), track(9, 'apple', [0.31, 0.16, 0.05]),
              track(3, 'banana', [0.3, 0.15, 0.04])]
    matched = perception.match_tracks(tracks, objects)
    assert matched['apple_1'][0].track_id == 9
    assert matched['apple_2'][0].track_id == 7
    assert matched['apple_2'][1] == pytest.approx(np.sqrt(0.01 ** 2 * 2))  # x and y only


def test_contacts_of_the_robot_only_above_the_force_floor():
    sample = StateSample({}, [Contact('panda_umi', 'finger', 'panda_umi', 'table', 2.0),
                              Contact('apple_1', 'base', 'table_top', 'x', 5.0),
                              Contact('panda_umi', 'link7', 'block_1', 'b', 0.05),
                              Contact('block_2', 'b', 'panda_umi', 'link6', 1.0)])
    found = offending_contacts([(1.0, sample)], 'panda_umi', 0.1)
    assert [c.link_b for _, c in found] == ['table', 'link6']
    assert len(offending_contacts([(1.0, sample)], 'panda_umi', 0.1, allowed=['block_2'])) == 1


def test_a_wildcard_cell_link_still_counts_the_arm_touching_it():
    sample = StateSample({}, [Contact('apple_1', 'baseLink', 'panda_umi', 'panda_umi_table', 1.2),
                              Contact('panda_umi', 'panda_umi_fr3_link7', 'panda_umi',
                                      'panda_umi_table', 3.0)])
    found = offending_contacts([(1.0, sample)], 'panda_umi', 0.1,
                               ignored=[['panda_umi_table', '*']])
    assert [c.link_a for _, c in found] == ['panda_umi_fr3_link7']


def test_structural_contacts_of_the_cell_are_ignored():
    sample = StateSample({}, [Contact('back_yn', 'back_yn_base_link', 'panda_umi',
                                      'panda_umi_table', 4.0),
                              Contact('panda_umi', 'panda_umi_fr3_link6', 'back_yn', 'x', 2.0)])
    ignored = [['panda_umi_table', 'back_yn']]
    found = offending_contacts([(1.0, sample)], 'panda_umi', 0.1, ignored=ignored)
    assert [c.link_a for _, c in found] == ['panda_umi_fr3_link6']


def diagnostics_message(values, name='/panda_umi_arm_peg/intel_peg'):
    status = NS(name=name, level=b'\x00', message='running',
                values=[NS(key=k, value=v) for k, v in values.items()])
    return NS(status=[NS(name='other', level=b'\x00', message='', values=[]), status])


def test_peg_diagnostics_are_parsed_and_summarised():
    first = peg.parse_diagnostics(diagnostics_message(
        {'active': 'true', 'solve_ms_p99': '0.4', 'output_freq_hz_mean': '998.0',
         'min_collision_distance': '0.031', 'recovery_active': 'false'}))
    second = peg.parse_diagnostics(diagnostics_message(
        {'active': 'false', 'solve_ms_p99': '1.2', 'output_freq_hz_mean': '990.0',
         'min_collision_distance': 'inf', 'recovery_active': 'true'}))
    assert first['_message'] == 'running' and first['_level'] == '0'
    summary = peg.diagnostics_summary([(0.0, first), (1.0, second)])
    assert summary['solve_ms_p99_max'] == 1.2
    assert summary['output_hz_min'] == 990.0
    assert summary['min_collision_distance'] == pytest.approx(0.031)
    assert (summary['inactive_windows'], summary['recovery_windows']) == (1, 1)
    assert peg.parse_diagnostics(NS(status=[])) is None


def test_engaged_rows_match_type_obstacle_and_activity():
    rows = [peg.Influence('collision', 'table_mesh', 'link8', 0.03, True),
            peg.Influence('collision', 'back_yn_pole', 'link6', 0.04, False),
            peg.Influence('self_collision', 'panda_umi_fr3_link0', 'link7', 0.04, True)]
    samples = [(0.0, rows)]
    assert len(peg.engaged(samples, ['collision'], 'table')) == 1
    assert not peg.engaged(samples, ['collision'], 'back_yn')
    assert len(peg.engaged(samples, ['collision', 'self_collision'])) == 2


def test_held_output_std_and_chatter():
    t = np.linspace(0.0, 2.0, 201)
    steady = [(s, np.full(7, 0.001)) for s in t]
    chatter = [(s, np.full(7, 0.05 * (-1) ** i)) for i, s in enumerate(t)]
    calm = peg.held_output(steady, 2.0, 1.0, 0.005)
    noisy = peg.held_output(chatter, 2.0, 1.0, 0.005)
    assert calm['std_max'] < 1e-9 and calm['sign_changes_max'] == 0
    assert noisy['std_max'] > 0.04 and noisy['sign_changes_max'] > 50


def test_graded_checks_warn_between_the_limits_and_fail_above_them():
    from harness.evidence import Evidence
    evidence = Evidence('graded')
    assert evidence.graded('fast', 0.8, 1.0, 2.0, reason='slow solve') == 'pass'
    assert evidence.graded('slow', 1.5, 1.0, 2.0, reason='slow solve') == 'warn'
    assert evidence.graded('slower', 2.5, 1.0, 2.0, reason='slow solve') == 'fail'
    assert evidence.graded('unknown', float('nan'), 1.0, 2.0) == 'fail'
    assert [c['ok'] for c in evidence.checks] == [True, True, False, False]
    assert [c['name'] for c in evidence.warnings] == ['slow']
    assert evidence.warning_lines() == ['slow: 1.5 (limit pass <= 1.0, warn <= 2.0) — slow solve']


def test_graded_min_checks_warn_between_the_limits_and_fail_below_them():
    from harness.evidence import Evidence
    evidence = Evidence('graded_min')
    assert evidence.graded_min('high', 980.0, 950.0, 600.0, reason='low rate') == 'pass'
    assert evidence.graded_min('mid', 750.0, 950.0, 600.0, reason='low rate') == 'warn'
    assert evidence.graded_min('low', 500.0, 950.0, 600.0, reason='low rate') == 'fail'
    assert evidence.graded_min('unknown', float('nan'), 950.0, 600.0) == 'fail'
    assert [c['ok'] for c in evidence.checks] == [True, True, False, False]
    assert [c['name'] for c in evidence.warnings] == ['mid']
    assert evidence.warning_lines() == ['mid: 750.0 (limit pass >= 950.0, warn >= 600.0) — low rate']


def test_an_advisory_warns_and_never_fails():
    from harness.evidence import Evidence
    evidence = Evidence('advisory')
    assert evidence.advisory('good', True, 1.0, '>= 0.5') is True
    assert evidence.advisory('bad', False, 0.1, '>= 0.5') is False
    assert [c['verdict'] for c in evidence.checks] == ['pass', 'warn']
    assert not evidence.failures
