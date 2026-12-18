# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Launch the control-mode orchestrator from a parameter file.

Starting the orchestrator calls no backend and switches no controller.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    """Create the package launch description."""
    default_params = PathJoinSubstitution([
        FindPackageShare('object_manipulation_primitives'), 'config', 'mode_orchestrator.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file', default_value=default_params,
            description='YAML parameter file of mode_orchestrator'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false', description='Use the ROS simulation clock'),
        Node(
            package='object_manipulation_primitives',
            executable='mode_orchestrator',
            name='mode_orchestrator',
            output='screen',
            parameters=[
                LaunchConfiguration('params_file'),
                {'use_sim_time': LaunchConfiguration('use_sim_time')},
            ],
        ),
    ])
