# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Starts the controllers and the differential IK of one robot joint group.

Included once per joint group by robot_control.launch.py. In simulation the group
controllers are spawned right away. On a real robot they are spawned only when
spawn_on_real is set, after a delay, because the robot driver owns ros2_control.
The intel_peg IK node starts when ik_params_file is set and start_ik is true;
robot_control.launch.py writes that file from the robot contract.
"""

import importlib.util
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

REAL_ROBOT_SPAWN_DELAY_SEC = 3.0


def _load_peg_config():
    """Load the intel_peg parameter helper module from this directory."""
    helper_path = os.path.join(os.path.dirname(__file__), 'intel_peg_config.py')
    spec = importlib.util.spec_from_file_location(
        'generic_robot_description_intel_peg_config', helper_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _arg(ctx, name: str) -> str:
    """Return the performed value of a launch argument."""
    return LaunchConfiguration(name).perform(ctx)


def _spawner(robot_id: str, arguments: list, parameters: list, real_robot: bool):
    """Return a controller spawner, delayed on a real robot."""
    node = Node(
        package='controller_manager',
        executable='spawner',
        namespace=robot_id,
        arguments=arguments + [
            '--controller-manager', f'/{robot_id}/controller_manager',
            '--controller-manager-timeout', '30',
        ],
        parameters=parameters,
        output='screen',
    )
    if real_robot:
        return TimerAction(period=REAL_ROBOT_SPAWN_DELAY_SEC, actions=[node])
    return node


def _controller_spawners(robot_id: str, active_controller: str, controllers: list,
                         use_sim_time: bool, real_robot: bool) -> list:
    """Return the spawners of the active controller and of the inactive ones."""
    parameters = [] if real_robot else [{'use_sim_time': use_sim_time}]
    spawners = []
    if active_controller:
        spawners.append(_spawner(robot_id, [active_controller], parameters, real_robot))
    for controller in controllers:
        if controller != active_controller:
            spawners.append(_spawner(robot_id, ['--inactive', controller], parameters,
                                     real_robot))
    return spawners


def launch_setup(ctx):
    """Build the spawner and IK actions of one joint group.

    Args:
        ctx: The launch context used to read the launch arguments.

    Returns:
        The actions to start.
    """
    robot_id = _arg(ctx, 'robot_id')
    group_name = _arg(ctx, 'group_name')
    active_controller = _arg(ctx, 'active_controller')
    controllers = [c.strip() for c in _arg(ctx, 'load_controllers').split(',') if c.strip()]
    use_sim_time = _arg(ctx, 'use_sim_time') == 'true'
    real_robot = _arg(ctx, 'enable_real_robot') == 'true'
    spawn_on_real = _arg(ctx, 'spawn_on_real') == 'true'
    start_controllers = _arg(ctx, 'start_control_controllers') == 'true'
    ik_params_file = _arg(ctx, 'ik_params_file')
    start_ik = _arg(ctx, 'start_ik') == 'true'

    nodes_to_start = []
    print(f"--| Loading joint group '{group_name}' for robot '{robot_id}'")
    print(f'----| Controllers: {controllers}')
    print(f'----| Active controller: {active_controller}')

    # On a real robot the robot driver spawns the controllers unless spawn_on_real is set.
    if not real_robot or (spawn_on_real and start_controllers):
        nodes_to_start.extend(_controller_spawners(
            robot_id, active_controller, controllers, use_sim_time, real_robot))
    else:
        print('----| Skipping controller spawning (real robot driver handles it)')

    if ik_params_file and start_ik:
        name = _arg(ctx, 'ik_node_name')
        print(f'----| Starting IK node {name}')
        nodes_to_start.append(_load_peg_config().include_node(name, ik_params_file, use_sim_time))
    elif ik_params_file:
        print(f"----| Skipping IK for group '{group_name}' (start_ik is false)")
    return nodes_to_start


def generate_launch_description():
    """Declare the arguments of one joint group and its setup function."""
    return LaunchDescription([
        DeclareLaunchArgument('robot_id'),
        DeclareLaunchArgument('group_name'),
        DeclareLaunchArgument('active_controller', default_value=''),
        DeclareLaunchArgument('load_controllers', default_value='',
                              description='Comma-separated controllers to load'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('enable_real_robot', default_value='false'),
        DeclareLaunchArgument('spawn_on_real', default_value='false'),
        DeclareLaunchArgument('start_control_controllers', default_value='true'),
        DeclareLaunchArgument('start_ik', default_value='true'),
        DeclareLaunchArgument('ik_node_name', default_value=''),
        DeclareLaunchArgument('ik_params_file', default_value='',
                              description='Parameters of the IK node; empty for no IK'),
        OpaqueFunction(function=launch_setup),
    ])
