# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Load and check the thresholds and scenarios of the integration suite."""

from pathlib import Path
from typing import Any, Dict, List

import yaml

CONFIG_DIR = Path(__file__).resolve().parent.parent / 'config'
ANCHORS = ('base', 'home', 'tower')
EXPECTATIONS = ('reach', 'blocked')
MODES = ('joint_velocity', 'joint_velocity_esdf')


class ConfigError(ValueError):
    """A threshold or scenario file is malformed."""


def load_yaml(path: Path) -> Dict[str, Any]:
    """A YAML mapping; anything else is an error."""
    data = yaml.safe_load(Path(path).read_text(encoding='utf-8'))
    if not isinstance(data, dict):
        raise ConfigError(f'{path}: expected a mapping')
    return data


def check_waypoint(scenario: str, index: int, waypoint: Dict[str, Any]) -> None:
    """Raise ConfigError when a waypoint is incomplete or unknown."""
    where = f'{scenario} waypoint {index}'
    anchor = str(waypoint.get('anchor', ''))
    if anchor not in ANCHORS and not anchor.startswith('object:'):
        raise ConfigError(f'{where}: unknown anchor {anchor!r}')
    position = waypoint.get('position', [0.0, 0.0, 0.0])
    if not (isinstance(position, list) and len(position) == 3):
        raise ConfigError(f'{where}: position must have three values')
    if waypoint.get('expect') not in EXPECTATIONS:
        raise ConfigError(f'{where}: expect must be one of {EXPECTATIONS}')
    rpy = waypoint.get('orientation_rpy')
    if rpy is not None and not (isinstance(rpy, list) and len(rpy) == 3):
        raise ConfigError(f'{where}: orientation_rpy must have three values')
    offset = waypoint.get('orientation_offset_rpy')
    if offset is not None and not (isinstance(offset, list) and len(offset) == 3):
        raise ConfigError(f'{where}: orientation_offset_rpy must have three values')
    if rpy is not None and offset is not None:
        raise ConfigError(f'{where}: give orientation_rpy or orientation_offset_rpy, not both')
    budget = waypoint.get('budget_s')
    if budget is not None and not (isinstance(budget, (int, float)) and budget > 0):
        raise ConfigError(f'{where}: budget_s must be a positive number of seconds')


def check_scenarios(scenarios: List[Dict[str, Any]], key: str) -> None:
    """Raise ConfigError for a malformed list of teleop scenarios."""
    names = set()
    for scenario in scenarios:
        name = scenario.get('name')
        if not name or name in names:
            raise ConfigError(f'{key}: scenario names must be present and unique ({name!r})')
        names.add(name)
        if scenario.get('mode') not in MODES:
            raise ConfigError(f'{name}: mode must be one of {MODES}')
        constraint = scenario.get('constraint', {})
        if not constraint.get('types'):
            raise ConfigError(f'{name}: constraint.types must list the expected rows')
        waypoints = scenario.get('waypoints') or []
        if not waypoints:
            raise ConfigError(f'{name}: no waypoints')
        for index, waypoint in enumerate(waypoints):
            check_waypoint(name, index, waypoint)
        if waypoints[-1].get('expect') != 'reach':
            raise ConfigError(f'{name}: the last waypoint must be reachable, to recover')


def load(thresholds: Path = CONFIG_DIR / 'thresholds.yaml',
         scenarios: Path = CONFIG_DIR / 'scenarios.yaml') -> Dict[str, Dict[str, Any]]:
    """Both files, checked: ``{'thresholds': ..., 'scenarios': ...}``."""
    limits = load_yaml(thresholds)
    plans = load_yaml(scenarios)
    for key in ('peg_scenarios', 'tower_scenarios'):
        check_scenarios(plans.get(key, []), key)
    return {'thresholds': limits, 'scenarios': plans}
