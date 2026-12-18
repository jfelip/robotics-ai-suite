# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Unit tests for shared scene_config loading and cross-package includes."""

from pathlib import Path
from typing import Dict

from physics_sim_scene.scene_config import load_scene_config, resolve_scene_path
import pytest


def _make_resolver(mapping: Dict[str, Path]):
    def _resolve(pkg_name: str) -> str:
        if pkg_name not in mapping:
            raise KeyError(pkg_name)
        return str(mapping[pkg_name])

    return _resolve


def test_cross_package_includes_support_pkg_slash_and_package_uri(tmp_path: Path) -> None:
    """Scenes can include fragments via both '<pkg>/...' and 'package://<pkg>/...'."""
    cell_pkg = tmp_path / 'share' / 'aic_cell'
    robot_pkg = tmp_path / 'share' / 'ur5e_config'
    (cell_pkg / 'config').mkdir(parents=True)
    (robot_pkg / 'config').mkdir(parents=True)

    (cell_pkg / 'config' / 'cell.yaml').write_text(
        'bodies:\n  - name: worktable\n',
        encoding='utf-8',
    )
    (robot_pkg / 'config' / 'robot.yaml').write_text(
        'robot_name: ur5e\nbodies:\n  - name: ${robot_name}\n',
        encoding='utf-8',
    )

    env_scene = tmp_path / 'env.yaml'
    env_scene.write_text(
        'include:\n'
        '  - aic_cell/config/cell.yaml\n'
        '  - package://ur5e_config/config/robot.yaml\n'
        'bodies:\n'
        '  - name: task_board\n',
        encoding='utf-8',
    )

    resolver = _make_resolver({'aic_cell': cell_pkg, 'ur5e_config': robot_pkg})
    scene = load_scene_config(str(env_scene), package_resolver=resolver)

    assert [b['name'] for b in scene['bodies']] == ['worktable', 'ur5e', 'task_board']


def test_extra_variables_override_scene_defaults(tmp_path: Path) -> None:
    """Caller-supplied extra_variables override top-level defaults during substitution."""
    scene_file = tmp_path / 'robot.yaml'
    scene_file.write_text(
        'robot_name: default_arm\nbodies:\n  - name: ${robot_name}\n',
        encoding='utf-8',
    )

    scene = load_scene_config(str(scene_file), extra_variables={'robot_name': 'left_ur5e'})
    assert scene['bodies'][0]['name'] == 'left_ur5e'


def test_circular_include_raises_value_error(tmp_path: Path) -> None:
    """Circular include graphs fail fast with a clear ValueError."""
    file_a = tmp_path / 'a.yaml'
    file_b = tmp_path / 'b.yaml'
    file_a.write_text('include: b.yaml\n', encoding='utf-8')
    file_b.write_text('include: a.yaml\n', encoding='utf-8')

    with pytest.raises(ValueError, match='Circular scene include'):
        load_scene_config(str(file_a))


def test_unknown_package_uri_raises_file_not_found(tmp_path: Path) -> None:
    """Unknown package:// URIs fail with FileNotFoundError."""
    resolver = _make_resolver({})
    with pytest.raises(FileNotFoundError, match='missing_pkg'):
        resolve_scene_path('package://missing_pkg/config/scene.yaml', package_resolver=resolver)
