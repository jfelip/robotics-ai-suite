# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Regression tests for standalone engine and scene launch."""

import importlib.util
from pathlib import Path

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
import pytest


@pytest.fixture
def engine_launch():
    """Load the launch file without starting ROS processes."""
    path = Path(__file__).parents[1] / 'launch' / 'ros_physics_engine.launch.py'
    spec = importlib.util.spec_from_file_location('physics_engine_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def launch_context(engine_launch, **overrides):
    """Resolve default arguments with optional caller overrides."""
    context = LaunchContext()
    for action in engine_launch.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            assert action.default_value is not None, action.name
            action.execute(context)
    context.launch_configurations.update(overrides)
    return context


def test_defaults_launch_pybullet_without_spawner(engine_launch, monkeypatch):
    """A plain launch must have valid defaults and no implicit scene."""
    monkeypatch.setattr(engine_launch, 'Node', lambda **kwargs: kwargs)
    actions = engine_launch._launch_setup(launch_context(engine_launch))
    assert len(actions) == 1
    parameters = actions[0]['parameters'][0]
    assert parameters == {
        'name': 'physics_sim',
        'paused': False,
        'gui': True,
        'timestep': 0.004,
        'n_substeps': 1,
        'cmd_timeout': 0.25,
        'hold_on_timeout': True,
        'body_state_rate': 250.0,
        'spin_calls_per_step': 3,
        'physics_engine': 'pybullet',
        'use_sim_time': True,
    }
    assert actions[0]['remappings'] == [('physics_sim/sim_time', '/clock')]


def test_publish_and_spin_settings_reach_the_node(engine_launch, monkeypatch):
    """The site's publish rate and callback count must reach the physics node."""
    monkeypatch.setattr(engine_launch, 'Node', lambda **kwargs: kwargs)
    context = launch_context(engine_launch, body_state_rate='60.0', spin_calls_per_step='1')
    parameters = engine_launch._launch_setup(context)[0]['parameters'][0]
    assert parameters['body_state_rate'] == 60.0
    assert parameters['spin_calls_per_step'] == 1


@pytest.mark.parametrize('overrides, message', [
    ({'body_state_rate': '0.0'}, 'body_state_rate'),
    ({'spin_calls_per_step': '0'}, 'spin_calls_per_step'),
])
def test_invalid_timing_settings_are_rejected(engine_launch, monkeypatch, overrides, message):
    monkeypatch.setattr(engine_launch, 'Node', lambda **kwargs: kwargs)
    with pytest.raises(ValueError, match=message):
        engine_launch._launch_setup(launch_context(engine_launch, **overrides))


def test_scene_launch_includes_spawner(engine_launch, tmp_path, monkeypatch):
    """The scene path and namespace must reach the existing body spawner."""
    scene = tmp_path / 'scene.yaml'
    scene.write_text('bodies: []\n', encoding='utf-8')
    monkeypatch.setattr(engine_launch, 'Node', lambda **kwargs: kwargs)
    monkeypatch.setattr(engine_launch, 'get_package_share_directory', lambda _: str(tmp_path))
    context = launch_context(
        engine_launch, sim_config_file=str(scene), sim_prefix='custom_sim', gui='false'
    )
    actions = engine_launch._launch_setup(context)
    assert actions[0]['parameters'][0]['gui'] is False
    assert actions[0]['remappings'] == [('custom_sim/sim_time', '/clock')]
    assert len(actions) == 2
    assert isinstance(actions[1], IncludeLaunchDescription)
    arguments = dict(actions[1].launch_arguments)
    assert arguments == {'sim_prefix': 'custom_sim', 'config_file': str(scene)}


@pytest.mark.parametrize(
    'overrides, error, message',
    [
        ({'timestep': '0'}, ValueError, 'timestep'),
        ({'timestep': '-1'}, ValueError, 'timestep'),
        ({'timestep': 'nan'}, ValueError, 'timestep'),
        ({'timestep': 'inf'}, ValueError, 'timestep'),
        ({'n_substeps': '0'}, ValueError, 'n_substeps'),
        ({'n_substeps': '-1'}, ValueError, 'n_substeps'),
        ({'physics_engine': 'gazebo'}, RuntimeError, 'physics_sim_gazebo'),
    ],
)
def test_invalid_arguments_fail_explicitly(engine_launch, overrides, error, message):
    """Bad arguments must not silently change the requested simulation."""
    with pytest.raises(error, match=message):
        engine_launch._launch_setup(launch_context(engine_launch, **overrides))


def test_missing_scene_fails_before_starting_node(engine_launch, tmp_path):
    """A scene typo must not leave an empty simulator running."""
    context = launch_context(engine_launch, sim_config_file=str(tmp_path / 'missing.yaml'))
    with pytest.raises(FileNotFoundError, match='Scene config does not exist'):
        engine_launch._launch_setup(context)
