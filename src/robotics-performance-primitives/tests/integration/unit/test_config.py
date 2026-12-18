# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""The shipped thresholds and scenarios load, and malformed ones are refused."""

import copy

import pytest

from harness import config
from harness.teleop import TeleopGains


@pytest.fixture(scope='module')
def shipped():
    return config.load()


def test_shipped_files_load(shipped):
    plans = shipped['scenarios']
    assert plans['peg_scenarios'] and plans['tower_scenarios']
    TeleopGains.from_config(shipped['thresholds']['teleop'])


def test_every_scenario_has_reach_and_blocked_variants(shipped):
    plans = shipped['scenarios']['peg_scenarios'] + shipped['scenarios']['tower_scenarios']
    expectations = {w['expect'] for s in plans for w in s['waypoints']}
    assert expectations == {'reach', 'blocked'}
    for scenario in plans:
        assert any(w['expect'] == 'blocked' or w.get('engage') for w in scenario['waypoints']), \
            f"{scenario['name']} never asks PEG to engage"


def test_scenario_names_carry_their_expectation(shipped):
    for scenario in shipped['scenarios']['peg_scenarios']:
        kinds = {w['expect'] for w in scenario['waypoints'][:-1]}
        if scenario['name'].endswith('_blocked'):
            assert 'blocked' in kinds
        else:
            assert kinds == {'reach'}


@pytest.mark.parametrize('change, message', [
    (lambda s: s['waypoints'][0].update(anchor='moon'), 'unknown anchor'),
    (lambda s: s['waypoints'][0].update(expect='maybe'), 'expect'),
    (lambda s: s['waypoints'][0].update(position=[0.0, 1.0]), 'three values'),
    (lambda s: s['waypoints'][-1].update(expect='blocked'), 'recover'),
    (lambda s: s.update(mode='joint_impedance'), 'mode'),
])
def test_malformed_scenarios_are_refused(shipped, change, message):
    scenario = copy.deepcopy(shipped['scenarios']['peg_scenarios'][1])
    change(scenario)
    with pytest.raises(config.ConfigError, match=message):
        config.check_scenarios([scenario], 'peg_scenarios')
