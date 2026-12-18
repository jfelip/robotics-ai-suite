# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Launch the manipulation coordinator from a parameter file."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    """Create the package launch description."""
    default_params = PathJoinSubstitution([
        FindPackageShare('object_manipulation_primitives'), 'config',
        'manipulation_coordinator.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file', default_value=default_params,
            description='YAML parameter file of manipulation_coordinator'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false', description='Use the ROS simulation clock'),
        Node(
            package='object_manipulation_primitives',
            executable='manipulation_coordinator',
            name='manipulation_coordinator',
            output='screen',
            parameters=[
                LaunchConfiguration('params_file'),
                {'use_sim_time': LaunchConfiguration('use_sim_time')},
            ],
        ),
    ])
