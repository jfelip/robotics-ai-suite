# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Start the online camera calibration node."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """Declare the config and use_sim_time arguments and start the node."""
    share = Path(get_package_share_directory('online_camera_calibration'))
    default_config = str(share / 'config' / 'online_camera_calibration.yaml')
    return LaunchDescription([
        DeclareLaunchArgument(
            'config', default_value=default_config,
            description='Calibration YAML file (configuration schema 2).'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use the /clock topic as the ROS time source.'),
        Node(
            package='online_camera_calibration',
            executable='online_camera_calibration_node',
            name='online_camera_calibration',
            parameters=[{
                'config': LaunchConfiguration('config'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }],
            output='screen',
        ),
    ])
