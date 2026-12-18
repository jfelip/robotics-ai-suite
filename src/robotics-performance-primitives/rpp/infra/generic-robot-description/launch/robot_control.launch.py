# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Robot control launch file: controller manager, joint group controllers, IK and planning.

Starts the simulation ros2_control node, the joint group controllers and the
differential IK nodes of each joint group that defines a kinematic chain, and
the MoveIt planning services when the robot's MoveIt package is installed.
Real robots run their own controller manager, so only the controllers and IK
are started in real mode.

This file can be launched on its own or included by robot_stack.launch.py.

Launch arguments:
    robot_config_pkg: Package containing the robot configuration.
    robot_config_file: Configuration file name in the config/ directory.
    tf_prefix: Robot TF prefix override.
    is_simulation: True for simulation, False for the real robot.
    robot_description_content: Pre-generated URDF content, optional.
    robot_description_xacro: Path to the robot xacro file, optional.
    robot_urdf_sim: Simulation URDF used by the IK nodes, optional.
"""

import importlib.util
import os
import re
from typing import NamedTuple
from collections.abc import Callable

from ament_index_python.packages import get_package_share_directory as FindPackageShare
from ament_index_python.packages import PackageNotFoundError
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, SetEnvironmentVariable,
                            SetLaunchConfiguration)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitution import Substitution
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile, ParameterValue


def _load_helper(file_name: str):
    """Load a helper module from the include/ directory of this package."""
    helper_path = os.path.join(os.path.dirname(__file__), 'include', file_name)
    spec = importlib.util.spec_from_file_location(
        f'generic_robot_description_{file_name[:-3]}', helper_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


contract_config = _load_helper('contract_config.py')
peg_config = _load_helper('intel_peg_config.py')

ESDF_STATIC_TF_ARGS = ('x', 'y', 'z', 'roll', 'pitch', 'yaw')
TRUE_VALUES = ('true', '1', 'yes', 'on')
FALSE_ENABLED_VALUES = ('false', '0', 'off', 'no')


def _is_true(value: str) -> bool:
    """Return True for the launch argument spellings that mean enabled."""
    return value.lower() in TRUE_VALUES


def _launch_arg(ctx, name: str) -> str:
    """Return the performed value of a launch argument."""
    return LaunchConfiguration(name).perform(ctx)


def _controller_manager_prefix(cpu_affinity: str):
    """Return the taskset prefix that pins ros2_control, or None when unset."""
    cpu_affinity = cpu_affinity.strip()
    if not cpu_affinity:
        return None
    if not re.fullmatch(r'\d+(?:-\d+)?(?:,\d+(?:-\d+)?)*', cpu_affinity):
        raise ValueError(
            'ros2_control_cpu_affinity must use taskset CPU-list syntax, '
            'for example 20 or 20-21'
        )
    return f'taskset --cpu-list {cpu_affinity}'


def _normalize_launch_arguments(arguments: dict) -> dict:
    """Convert launch argument values to strings, keeping substitutions."""
    return {
        name: value if isinstance(value, Substitution) else str(value)
        for name, value in arguments.items()
    }


def _robot_description_command(contract, arg_context, mode, robot_id, tf_prefix,
                               sim_prefix, xacro, is_simulation) -> Command:
    """Build the xacro command that renders the robot description."""
    sim_prefix_param = f' sim_prefix:={sim_prefix}' if sim_prefix else ''
    prefix_param = f' prefix:={tf_prefix}' if tf_prefix else ''
    command = [
        'xacro ',
        xacro,
        f' robot_name:={robot_id}',
        f' {prefix_param}',
        f' {sim_prefix_param}',
        f' is_simulation:={str(is_simulation).lower()}',
        ' ros2_control_real:=false',
        ' generate_ros2_control_tag:=true',
    ]
    contract_config.append_xacro_args(
        command, contract_config.description_xacro_args(contract, mode, arg_context))
    return Command(command)


def _controller_manager_nodes(package: str, robot_id: str, control_loop_rate,
                              use_sim_time: bool, robot_description, cpu_prefix,
                              controller_files: list) -> list:
    """Return the simulation ros2_control node and its joint state broadcaster."""
    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        prefix=cpu_prefix,
        namespace=robot_id,
        parameters=[
            {'robot_description': ParameterValue(robot_description, value_type=str)},
            {'update_rate': control_loop_rate},
            {'use_sim_time': use_sim_time},
        ] + controller_files,
        output='screen',
        remappings=[('~/robot_description', f'/{robot_id}/robot_description')],
    )
    broadcaster_node = Node(
        package='controller_manager',
        executable='spawner',
        namespace=robot_id,
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager',
            f'/{robot_id}/controller_manager',
            '--controller-manager-timeout',
            '30',
        ],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
    )
    return [control_node, broadcaster_node]


def _esdf_static_tf_node(ctx, use_sim_time: bool):
    """Return the static transform from the workcell to the ESDF frame, if enabled."""
    if not _is_true(_launch_arg(ctx, 'publish_esdf_static_tf')):
        return None
    parent = _launch_arg(ctx, 'esdf_static_tf_parent_frame')
    child = _launch_arg(ctx, 'esdf_static_tf_child_frame')
    if not parent or not child:
        print('--| WARNING: ESDF static TF requested without parent/child frame. Skipping.')
        return None
    print(f'--| Publishing ESDF static TF: {parent} -> {child}')
    xyz = [_launch_arg(ctx, f'esdf_static_tf_{axis}') for axis in ESDF_STATIC_TF_ARGS[:3]]
    rpy = [_launch_arg(ctx, f'esdf_static_tf_{axis}') for axis in ESDF_STATIC_TF_ARGS[3:]]
    return Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='esdf_static_tf_publisher',
        arguments=[
            '--x', xyz[0], '--y', xyz[1], '--z', xyz[2],
            '--roll', rpy[0], '--pitch', rpy[1], '--yaw', rpy[2],
            '--frame-id', parent,
            '--child-frame-id', child,
        ],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
    )


class _GroupContext(NamedTuple):
    """Robot-wide values shared by the joint group includes."""

    arg_context: dict
    robot_id: str
    package_share: str
    robot_type: str
    robot_urdf_sim: str
    common_args: dict
    params: dict
    ik_overrides: dict
    prefix: Callable[[str], str]


def _ik_parameters_file(group_name: str, group_config: dict, group: _GroupContext) -> str:
    """Write the IK node parameters of a joint group and return the file path."""
    robot_urdf = group.robot_urdf_sim or peg_config.ik_urdf_path(
        contract_config.render_value(group_config.get('robot_urdf', ''), group.arg_context),
        group.package_share, group.robot_type)
    parameters = peg_config.node_parameters(
        group.params, group_name, group_config,
        robot_id=group.robot_id, prefix=group.prefix, robot_urdf=robot_urdf)
    parameters.update(group.ik_overrides)
    name = peg_config.node_name(group.robot_id, group_name)
    return peg_config.write_parameters_file(name, parameters)


def _joint_group_includes(robot_groups: dict, group: _GroupContext) -> list:
    """Return the include actions that start the controllers and IK of each group."""
    includes = []
    ik_groups = peg_config.ik_groups(robot_groups)
    print('\n--| Loading controllers for robot joint groups:')
    for group_name, group_config in robot_groups.items():
        if 'controllers_config_file' not in group_config:
            print(f"    Skipping group '{group_name}': no controllers_config_file")
            continue
        has_ik = group_name in ik_groups
        print(f"    Group '{group_name}': IK {'enabled' if has_ik else 'disabled'}")
        launch_args = {
            **group.common_args,
            'group_name': group_name,
            'active_controller': group_config.get('active_controller', ''),
            'load_controllers': ','.join(group_config.get('load_controllers', [])),
            'spawn_on_real': str(group_config.get('spawn_on_real', False)).lower(),
            # Set for every group: launch arguments of an include leak into the next one.
            'ik_node_name': '',
            'ik_params_file': '',
        }
        if has_ik:
            launch_args['ik_node_name'] = peg_config.node_name(group.robot_id, group_name)
            launch_args['ik_params_file'] = _ik_parameters_file(group_name, group_config, group)
        includes.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                FindPackageShare('generic_robot_description'), 'launch', 'include',
                'robot_joint_group.launch.py')),
            launch_arguments=_normalize_launch_arguments(launch_args).items(),
        ))
    return includes


def _moveit_package(planning: dict, hardware_package: str) -> str:
    """Return the MoveIt package to start, or '' when planning is disabled."""
    if str(planning['enabled']).lower() in FALSE_ENABLED_VALUES:
        return ''
    return planning['package'] or hardware_package.replace('_description', '_moveit_config')


def _moveit_installed(package: str) -> bool:
    """Return True when the MoveIt package is installed."""
    if not package:
        return False
    try:
        FindPackageShare(package)
    except PackageNotFoundError:
        print(f"\n--| WARNING: MoveIt package '{package}' not found. Skipping motion planning.")
        return False
    return True


def _moveit_include(package: str, planning: dict, mode: str, arg_context: dict,
                    robot_id: str, tf_prefix: str, robot_description_xacro: str):
    """Return the include action that starts the MoveIt planning services."""
    planning_args = {
        'robot_ns': f'{robot_id}',
        'tf_prefix': f'{tf_prefix}',
        'robot_description_file': robot_description_xacro,
    }
    planning_args.update(contract_config.render_args(planning['launch_args'], mode, arg_context))
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            FindPackageShare(package), 'launch', planning['launch_file'])),
        launch_arguments=planning_args.items(),
    )


def launch_setup(ctx):
    """Build the control nodes and includes of the robot.

    Args:
        ctx: The launch context used to read the launch arguments.

    Returns:
        The actions to start, or an empty list when the configuration is incomplete.
    """
    nodes_to_start = []
    try:
        contract = contract_config.load_contract(
            _launch_arg(ctx, 'robot_config_pkg'), _launch_arg(ctx, 'robot_config_file'))
    except FileNotFoundError as error:
        print(f'ERROR: {error}')
        return []

    config_params = contract['params']
    runtime = contract_config.resolve_runtime(contract, {
        'robot_id': _launch_arg(ctx, 'robot_id'),
        'tf_prefix': _launch_arg(ctx, 'tf_prefix'),
        'is_simulation': _launch_arg(ctx, 'is_simulation'),
    })
    simulation = contract_config.apply_sim_prefix(
        contract_config.simulation_config(contract), _launch_arg(ctx, 'sim_prefix'))
    arg_context = contract_config.context_for_args(contract, runtime, simulation)

    is_simulation = runtime['is_simulation']
    tf_prefix = runtime['tf_prefix']
    robot_id = runtime['robot_id']
    real_robot = runtime['enable_real_robot_control']
    mode = 'real' if real_robot else 'simulation'
    controller_manager_prefix = _controller_manager_prefix(
        _launch_arg(ctx, 'ros2_control_cpu_affinity'))
    start_controllers = _is_true(_launch_arg(ctx, 'start_control_controllers'))
    start_ik = _is_true(_launch_arg(ctx, 'start_ik'))

    # The controller YAML files read $(var robot_ns) and $(var tf_prefix).
    nodes_to_start.append(SetLaunchConfiguration('robot_ns', robot_id))
    nodes_to_start.append(SetLaunchConfiguration('tf_prefix', tf_prefix))

    package = contract['package']
    package_share = FindPackageShare(package)
    robot_type = contract_config.robot_type(contract)
    control_loop_rate = config_params['CONTROL_LOOP_RATE']

    def prefix_name(name: str) -> str:
        return contract_config.prefix_link_name(name, tf_prefix)

    hardware_package = contract_config.driver_config(contract, mode)['package'] or package
    robot_groups = config_params.get('ROBOT_JOINT_GROUPS', {})
    if not robot_groups:
        print('ERROR: No ROBOT_JOINT_GROUPS defined in configuration.')
        return []

    robot_description_xacro = (_launch_arg(ctx, 'robot_description_xacro')
                               or contract_config.description_xacro_path(contract))
    robot_description_content = _launch_arg(ctx, 'robot_description_content')
    print(f'\n=== Robot Control for {robot_id} ===')
    print('Mode: REAL ROBOT (controller manager handled by robot driver)' if real_robot
          else 'Mode: SIMULATION')

    if not real_robot:
        print('--| Starting controller manager')
        controller_files = [ParameterFile(
            PathJoinSubstitution([FindPackageShare(package), 'config', 'controller_manager.yaml']),
            allow_substs=True)]
        for group_config in robot_groups.values():
            if 'controllers_config_file' in group_config:
                controllers_file = contract_config.render_value(
                    group_config['controllers_config_file'], arg_context)
                controller_files.append(ParameterFile(
                    PathJoinSubstitution([FindPackageShare(package), 'config', controllers_file]),
                    allow_substs=True))
        robot_description = robot_description_content or _robot_description_command(
            contract, arg_context, mode, robot_id, tf_prefix,
            simulation['prefix'], robot_description_xacro, is_simulation)
        nodes_to_start.extend(_controller_manager_nodes(
            package, robot_id, control_loop_rate, is_simulation, robot_description,
            controller_manager_prefix, controller_files))
    else:
        print('--| Skipping controller manager (real robot driver handles it)')

    static_tf = _esdf_static_tf_node(ctx, is_simulation)
    if static_tf is not None:
        nodes_to_start.append(static_tf)

    group = _GroupContext(
        arg_context=arg_context,
        robot_id=robot_id,
        package_share=package_share,
        robot_type=robot_type,
        robot_urdf_sim=_launch_arg(ctx, 'robot_urdf_sim'),
        common_args={
            'robot_id': robot_id,
            'use_sim_time': str(is_simulation).lower(),
            'enable_real_robot': str(real_robot).lower(),
            'start_control_controllers': str(start_controllers).lower(),
            'start_ik': str(start_ik).lower(),
        },
        params=config_params,
        ik_overrides=peg_config.overrides({
            'cpu_affinity': _launch_arg(ctx, 'ik_cpu_affinity'),
            'background_cpu_affinity': _launch_arg(ctx, 'ik_background_cpu_affinity'),
        }),
        prefix=prefix_name,
    )
    nodes_to_start.extend(_joint_group_includes(robot_groups, group))

    planning = contract_config.moveit_config(contract)
    moveit_package = _moveit_package(planning, hardware_package)
    if _is_true(_launch_arg(ctx, 'start_moveit')) and _moveit_installed(moveit_package):
        print(f'\n--| Starting MoveIt planning services: {moveit_package}')
        nodes_to_start.append(_moveit_include(
            moveit_package, planning, mode, arg_context, robot_id, tf_prefix,
            robot_description_xacro))

    print('\n=== Robot Control setup complete ===\n')
    return nodes_to_start


def generate_launch_description():
    """Declare the arguments and the setup function of this launch file."""
    args = [
        DeclareLaunchArgument('robot_id', default_value='',
                              description='Optional robot instance ID override'),
        DeclareLaunchArgument('tf_prefix', default_value='',
                              description='Robot unique identifier (namespace) followed by _'),
        DeclareLaunchArgument('robot_config_pkg',
                              description='Package containing robot configuration files'),
        DeclareLaunchArgument('robot_config_file', default_value='default_params.yaml',
                              description='Configuration file name (in config/ directory)'),
        DeclareLaunchArgument('is_simulation', default_value='',
                              description='True for simulation, False for real robot'),
        DeclareLaunchArgument(
            'start_control_controllers', default_value='true',
            description='Spawn command controllers from the generic control launch'),
        DeclareLaunchArgument(
            'ros2_control_cpu_affinity', default_value='',
            description='Optional taskset CPU list for the simulation ros2_control process'),
        DeclareLaunchArgument(
            'ik_cpu_affinity', default_value='',
            description='CPU list of the control-loop thread of the IK nodes'),
        DeclareLaunchArgument(
            'ik_background_cpu_affinity', default_value='',
            description='CPU list of the other threads of the IK nodes'),
        DeclareLaunchArgument(
            'start_ik', default_value='true',
            description='Start the intel_peg IK node of each joint group with a kinematic chain'),
        DeclareLaunchArgument(
            'start_moveit', default_value='true',
            description='Start MoveIt planning services when the MoveIt package is installed'),
        DeclareLaunchArgument(
            'robot_description_content', default_value='',
            description='Pre-generated robot description URDF content (optional)'),
        DeclareLaunchArgument('robot_description_xacro', default_value='',
                              description='Path to robot description XACRO file (optional)'),
        DeclareLaunchArgument(
            'sim_prefix', default_value='',
            description=('Simulation transport prefix; overrides SIMULATION.prefix, '
                         'which overrides physics_sim')),
        DeclareLaunchArgument('robot_urdf_sim', default_value='',
                              description='Path to simulation URDF file for IK (optional)'),
        DeclareLaunchArgument(
            'publish_esdf_static_tf', default_value='false',
            description='Publish a static transform from the workcell to the ESDF frame'),
        DeclareLaunchArgument(
            'esdf_static_tf_parent_frame', default_value='world',
            description='Parent frame of the optional ESDF static transform'),
        DeclareLaunchArgument(
            'esdf_static_tf_child_frame', default_value='workcell_volume',
            description='Child frame of the optional ESDF static transform'),
    ]
    args += [
        DeclareLaunchArgument(f'esdf_static_tf_{axis}', default_value='0.0',
                              description=f'ESDF static transform {axis}')
        for axis in ESDF_STATIC_TF_ARGS
    ]

    env_actions = []
    ros_discovery_server = os.environ.get('ROS_DISCOVERY_SERVER', '')
    if ros_discovery_server:
        env_actions.append(SetEnvironmentVariable('ROS_DISCOVERY_SERVER', ros_discovery_server))
        print(f'[DDS] Using Discovery Server: {ros_discovery_server}')
    fastrtps_profiles = os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE', '')
    if fastrtps_profiles:
        env_actions.append(
            SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', fastrtps_profiles))

    ld = LaunchDescription(env_actions + args)
    ld.add_action(OpaqueFunction(function=launch_setup))
    return ld
