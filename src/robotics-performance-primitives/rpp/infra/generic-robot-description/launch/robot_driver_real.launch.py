# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Placeholder real-robot driver adapter.

The contract requires every robot package to provide a real-robot driver launch
file. This placeholder only declares the normalized arguments and logs a warning.
A real robot package replaces it with the launch file of its hardware driver.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    """Declare the normalized adapter arguments and a placeholder warning."""
    namespace_arg = DeclareLaunchArgument('robot_ns', description='Robot namespace')
    tf_prefix_arg = DeclareLaunchArgument('tf_prefix', description='TF prefix for the robot')
    robot_xacro_arg = DeclareLaunchArgument(
        'robot_description_file', description='Path to the robot xacro file')

    robot_ns = LaunchConfiguration('robot_ns')
    tf_prefix = LaunchConfiguration('tf_prefix')
    robot_xacro = LaunchConfiguration('robot_description_file')

    warning = LogInfo(
        msg=(f'[robot_driver_real.launch.py] WARNING: This is a placeholder launchfile. '
             f'robot_ns={robot_ns}, tf_prefix={tf_prefix}, robot_xacro={robot_xacro}'))

    return LaunchDescription([
        namespace_arg,
        tf_prefix_arg,
        robot_xacro_arg,
        warning,
    ])
