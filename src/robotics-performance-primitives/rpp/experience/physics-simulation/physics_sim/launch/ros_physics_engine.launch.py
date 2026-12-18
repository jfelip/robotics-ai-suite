# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Launch the physics wrapper and optionally spawn a scene."""

import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context: LaunchContext) -> list:
    sim_prefix = LaunchConfiguration('sim_prefix').perform(context)
    physics_engine = LaunchConfiguration('physics_engine').perform(context)
    paused = LaunchConfiguration('paused').perform(context) == 'true'
    gui = LaunchConfiguration('gui').perform(context) == 'true'
    timestep = float(LaunchConfiguration('timestep').perform(context))
    n_substeps = int(LaunchConfiguration('n_substeps').perform(context))
    cmd_timeout = float(LaunchConfiguration('cmd_timeout').perform(context))
    hold_on_timeout = LaunchConfiguration('hold_on_timeout').perform(context) == 'true'
    body_state_rate = float(LaunchConfiguration('body_state_rate').perform(context))
    spin_calls_per_step = int(LaunchConfiguration('spin_calls_per_step').perform(context))
    sim_config_file = LaunchConfiguration('sim_config_file').perform(context)

    if not math.isfinite(timestep) or timestep <= 0:
        raise ValueError('timestep must be finite and greater than zero')
    if n_substeps < 1:
        raise ValueError('n_substeps must be at least one')
    if not math.isfinite(cmd_timeout) or cmd_timeout < 0:
        raise ValueError('cmd_timeout must be finite and non-negative')
    if not math.isfinite(body_state_rate) or body_state_rate <= 0:
        raise ValueError('body_state_rate must be finite and greater than zero')
    if spin_calls_per_step < 1:
        raise ValueError('spin_calls_per_step must be at least one')
    if sim_config_file:
        sim_config_file = str(Path(sim_config_file).expanduser().resolve())
        if not Path(sim_config_file).is_file():
            raise FileNotFoundError(f'Scene config does not exist: {sim_config_file}')
    if physics_engine == 'gazebo':
        raise RuntimeError(
            'Gazebo is provided by physics_sim_gazebo. Launch '
            'physics_sim_gazebo/ros_physics_engine.launch.py instead.'
        )

    actions = [
        Node(
            package='physics_sim',
            executable='PhysicsSimulation.py',
            name=f'{sim_prefix}_sim',
            output='screen',
            parameters=[{
                'name': sim_prefix,
                'paused': paused,
                'gui': gui,
                'timestep': timestep,
                'n_substeps': n_substeps,
                'cmd_timeout': cmd_timeout,
                'hold_on_timeout': hold_on_timeout,
                'body_state_rate': body_state_rate,
                'spin_calls_per_step': spin_calls_per_step,
                'physics_engine': physics_engine,
                'use_sim_time': True,
            }],
            remappings=[(f'{sim_prefix}/sim_time', '/clock')],
        ),
    ]
    if sim_config_file:
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    str(
                        Path(get_package_share_directory('physics_sim'))
                        / 'launch' / 'body_spawner.launch.py'
                    )
                ),
                launch_arguments={
                    'sim_prefix': sim_prefix,
                    'config_file': sim_config_file,
                }.items(),
            )
        )
    return actions


def generate_launch_description() -> LaunchDescription:
    """Return runnable defaults and optional scene-spawning support."""
    return LaunchDescription([
        DeclareLaunchArgument('paused', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('timestep', default_value='0.004'),
        DeclareLaunchArgument('n_substeps', default_value='1'),
        DeclareLaunchArgument('cmd_timeout', default_value='0.25'),
        DeclareLaunchArgument('hold_on_timeout', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('body_state_rate', default_value='250.0'),
        DeclareLaunchArgument('spin_calls_per_step', default_value='3'),
        DeclareLaunchArgument('sim_config_file', default_value=''),
        DeclareLaunchArgument('sim_prefix', default_value='physics_sim'),
        DeclareLaunchArgument('physics_engine', default_value='pybullet'),
        OpaqueFunction(function=_launch_setup),
    ])
