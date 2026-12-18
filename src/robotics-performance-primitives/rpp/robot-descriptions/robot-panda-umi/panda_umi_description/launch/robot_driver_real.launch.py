# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Launch the real Panda UMI using unmodified Franka ROS 2 packages."""

import os
import re
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile
import xacro


def _controller_manager_prefix(cpu_affinity: str) -> str | None:
    cpu_affinity = cpu_affinity.strip()
    if not cpu_affinity:
        return None
    if not re.fullmatch(r'\d+(?:-\d+)?(?:,\d+(?:-\d+)?)*', cpu_affinity):
        raise ValueError(
            'ros2_control_cpu_affinity must use taskset CPU-list syntax, '
            'for example 20 or 20-21'
        )
    return f'taskset --cpu-list {cpu_affinity}'


def _cyclonedds_config() -> str:
    """Find the one DDS profile at the workspace source root."""
    configured = os.environ.get('CYCLONEDDS_URI', '')
    if configured:
        path = Path(configured.removeprefix('file://'))
        if not path.is_file():
            raise FileNotFoundError(f'Configured CycloneDDS file does not exist: {path}')
        return str(path)
    candidates = []
    workspace_source = os.environ.get('RPP_WS_SRC')
    if workspace_source:
        candidates.append(os.path.join(workspace_source, 'cyclonedds.xml'))
    package_share = get_package_share_directory('panda_umi_description')
    candidates.append(os.path.join(
        Path(package_share).parents[3], 'src', 'cyclonedds.xml'))
    candidates.append(os.path.join(
        os.path.dirname(__file__), '../../../../../cyclonedds.xml'))
    for candidate in candidates:
        candidate = os.path.abspath(candidate)
        if os.path.isfile(candidate):
            return candidate
    raise FileNotFoundError(
        'Root CycloneDDS configuration not found; checked: '
        + ', '.join(os.path.abspath(candidate) for candidate in candidates)
    )


def _controller_spawner(namespace: str, controller: str, inactive: bool = False) -> Node:
    arguments = [
        controller,
        '--controller-manager',
        f'/{namespace}/controller_manager',
    ]
    if inactive:
        arguments.append('--inactive')
    return Node(
        package='controller_manager',
        executable='spawner',
        arguments=arguments,
        output='screen',
    )


def launch_setup(context):
    namespace = LaunchConfiguration('robot_ns').perform(context)
    joint_prefix = LaunchConfiguration('arm_prefix').perform(context)
    robot_ip = LaunchConfiguration('robot_ip').perform(context).strip()
    use_fake_hardware = (
        LaunchConfiguration('use_fake_hardware').perform(context).lower() == 'true'
    )
    if not use_fake_hardware and not robot_ip:
        raise ValueError(
            "Launch argument 'robot_ip' is required when use_fake_hardware is false."
        )
    load_gripper = (
        LaunchConfiguration('start_gripper_node').perform(context).lower() == 'true'
    )
    start_robot_state_publisher = (
        LaunchConfiguration('start_robot_state_publisher').perform(context).lower() == 'true'
    )
    start_control_controllers = (
        LaunchConfiguration('start_control_controllers').perform(context).lower() == 'true'
    )
    active_controller = LaunchConfiguration('active_controller').perform(context)
    load_controllers = [
        controller.strip()
        for controller in LaunchConfiguration('load_controllers').perform(context).split(',')
        if controller.strip()
    ]

    robot_description = xacro.process_file(
        LaunchConfiguration('robot_description_file').perform(context),
        mappings={
            'robot_name': namespace,
            'prefix': joint_prefix,
            'is_simulation': 'false',
            'use_upstream_franka': 'true',
            'with_sc': 'false',
            'ros2_control_real': 'true',
            'generate_ros2_control_tag': 'false',
            'robot_ip': robot_ip,
            'use_fake_hardware': str(use_fake_hardware).lower(),
            'fake_sensor_commands': 'false',
        },
    ).toprettyxml(indent='  ')

    cyclonedds_config = _cyclonedds_config()
    nodes = [SetEnvironmentVariable('CYCLONEDDS_URI', cyclonedds_config)]
    if start_robot_state_publisher:
        nodes.append(Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace=namespace,
            parameters=[{
                'robot_description': robot_description,
                'publish_frequency': 250.0,
            }],
            output='screen',
        ))

    nodes.append(Node(
        package='controller_manager',
        executable='ros2_control_node',
        prefix=_controller_manager_prefix(
            LaunchConfiguration('ros2_control_cpu_affinity').perform(context)
        ),
        namespace=namespace,
        parameters=[
            ParameterFile(
                LaunchConfiguration('controllers_yaml'),
                allow_substs=True,
            ),
            {'robot_type': 'fr3'},
            {'load_gripper': load_gripper},
            {'robot_description': robot_description},
        ],
        output='screen',
        on_exit=Shutdown(),
    ))

    joint_state_sources = ['franka/joint_states']
    if load_gripper and not use_fake_hardware:
        joint_state_sources.append('franka_gripper/joint_states')
    nodes.append(Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        namespace=namespace,
        parameters=[{'source_list': joint_state_sources, 'rate': 1000.0}],
        output='screen',
    ))
    nodes.append(Node(
        package='controller_manager',
        executable='spawner',
        namespace=namespace,
        arguments=[
            'joint_state_broadcaster',
            '--controller-ros-args',
            f'--remap joint_states:={joint_state_sources[0]}',
        ],
        output='screen',
    ))

    if not use_fake_hardware:
        nodes.append(_controller_spawner(namespace, 'franka_robot_state_broadcaster'))
        nodes.append(Node(
            package='panda_umi_description',
            executable='hardware_recovery',
            namespace=namespace,
            parameters=[{
                'recovery_action': 'action_server/error_recovery',
                'controller_manager': 'controller_manager',
                'hardware_component': f'{joint_prefix}FrankaHardwareInterface',
                'state_broadcaster': 'joint_state_broadcaster',
                'recovery_service': 'recover_hardware',
            }],
            output='screen',
        ))

    if load_gripper and not use_fake_hardware:
        gripper_config = LaunchConfiguration('gripper_config').perform(context)
        nodes.append(Node(
            package='franka_continuous_gripper',
            executable='franka_continuous_gripper_node',
            name='franka_gripper',
            namespace=namespace,
            parameters=[{
                'robot_ip': robot_ip,
                'joint_names': [
                    f'{joint_prefix}fr3_finger_joint1',
                    f'{joint_prefix}fr3_finger_joint2',
                ],
            }, gripper_config],
            output='screen',
        ))

    if start_control_controllers:
        if active_controller:
            nodes.append(_controller_spawner(namespace, active_controller))
        for controller in load_controllers:
            if controller != active_controller:
                nodes.append(_controller_spawner(namespace, controller, inactive=True))

    return nodes


def generate_launch_description():
    package_share = get_package_share_directory('panda_umi_description')
    return LaunchDescription([
        DeclareLaunchArgument('robot_ns', description='Robot namespace'),
        DeclareLaunchArgument('tf_prefix', description='TF and joint prefix'),
        DeclareLaunchArgument(
            'arm_prefix',
            default_value=LaunchConfiguration('tf_prefix'),
            description='Alias used by controller YAML substitutions',
        ),
        DeclareLaunchArgument(
            'robot_description_file',
            description='Path to the Panda UMI xacro file',
        ),
        DeclareLaunchArgument(
            'robot_ip',
            default_value='',
            description='IP address of the Franka robot (required when use_fake_hardware is false)',
        ),
        DeclareLaunchArgument(
            'use_fake_hardware',
            default_value='false',
            description='Use Franka mock hardware',
        ),
        DeclareLaunchArgument(
            'start_gripper_node',
            default_value='true',
            description='Start the continuous Franka gripper adapter on real hardware',
        ),
        DeclareLaunchArgument('start_robot_state_publisher', default_value='true'),
        DeclareLaunchArgument(
            'controllers_yaml',
            default_value=os.path.join(package_share, 'config', 'fr3_controllers.yaml'),
            description='Controller-manager configuration for Panda UMI',
        ),
        DeclareLaunchArgument(
            'gripper_config',
            default_value=os.path.join(
                get_package_share_directory('franka_continuous_gripper'),
                'config', 'franka_continuous_gripper.yaml',
            ),
            description='Mounted continuous-gripper configuration',
        ),
        DeclareLaunchArgument(
            'start_control_controllers',
            default_value='true',
            description='Start the RPP arm controllers in this launch',
        ),
        DeclareLaunchArgument(
            'active_controller',
            default_value='arm_forward_velocity_controller',
            description='Controller to start active',
        ),
        DeclareLaunchArgument(
            'load_controllers',
            default_value='arm_forward_velocity_controller',
            description='Comma-separated controllers to load; non-active ones start inactive',
        ),
        DeclareLaunchArgument(
            'ros2_control_cpu_affinity',
            default_value='',
            description='Optional taskset CPU list applied only to ros2_control_node',
        ),
        OpaqueFunction(function=launch_setup),
    ])
