# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
r"""
Start the robot geometry mask publisher, and optionally its PointCloud2 visualizer.

The robot is given as a URDF or xacro file. The Panda UMI reference parameters are in
config/panda_umi.yaml; a launch of that robot is, for example:

  ros2 launch rpp_robot_geometry_mask robot_geometry_mask.launch.py \\
    robot_description_file:=<path>/panda_umi.urdf.xacro \\
    xacro_args:='prefix:=panda_umi_ is_simulation:=true use_upstream_franka:=false' \\
    config_file:=<path>/panda_umi.yaml
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    """Declare the arguments and start the mask node and the optional visualizer."""
    package_share = FindPackageShare('rpp_robot_geometry_mask')
    arguments = [
        DeclareLaunchArgument(
            'robot_description_file',
            description='URDF or xacro file that describes the robot collision geometry.'),
        DeclareLaunchArgument(
            'xacro_args', default_value='',
            description='Arguments passed to xacro after the description file, for example '
                        "'prefix:=panda_umi_ is_simulation:=true'."),
        DeclareLaunchArgument(
            'config_file',
            default_value=PathJoinSubstitution([package_share, 'config', 'panda_umi.yaml']),
            description='Mask node parameter file. The default is the Panda UMI reference.'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use the ROS simulation clock.'),
        DeclareLaunchArgument(
            'debug_timing', default_value='false',
            description='Print one-second mask pipeline timing aggregates.'),
        DeclareLaunchArgument(
            'enable_debug_visualizer', default_value='false',
            description='Start the PointCloud2 and bounds visualizer.'),
    ]

    robot_description = ParameterValue(
        Command([
            FindExecutable(name='xacro'), ' ',
            LaunchConfiguration('robot_description_file'), ' ',
            LaunchConfiguration('xacro_args'),
        ]),
        value_type=str)

    mask_node = Node(
        package='rpp_robot_geometry_mask',
        executable='robot_geometry_mask_node',
        name='robot_geometry_mask',
        output='screen',
        parameters=[
            LaunchConfiguration('config_file'),
            {
                'robot_description': robot_description,
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'debug_timing': LaunchConfiguration('debug_timing'),
            },
        ],
    )

    visualizer_node = Node(
        package='rpp_robot_geometry_mask',
        executable='robot_geometry_mask_visualizer',
        name='robot_geometry_mask_visualizer',
        output='screen',
        condition=IfCondition(LaunchConfiguration('enable_debug_visualizer')),
        parameters=[
            LaunchConfiguration('config_file'),
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
        ],
    )

    return LaunchDescription(arguments + [mask_node, visualizer_node])
