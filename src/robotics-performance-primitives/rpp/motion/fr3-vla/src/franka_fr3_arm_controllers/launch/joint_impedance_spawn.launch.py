# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Load the FR3 joint impedance controller inactive into a running controller manager.

Only the spawner runs: no robot driver and no controller is activated. The controller reads its
parameters from the controller manager's configuration (robot-panda-umi controllers_yaml), so no
parameter file is passed here.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def spawn_setup(context):
    robot_ns = LaunchConfiguration("robot_ns").perform(context)
    timeout = LaunchConfiguration("controller_timeout").perform(context)
    return [
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "joint_impedance_controller",
                "--inactive",
                "--controller-manager", f"/{robot_ns}/controller_manager",
                "--controller-manager-timeout", timeout,
                "--service-call-timeout", "10",
            ],
            output="screen",
        )
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot_ns", default_value="panda_umi"),
        DeclareLaunchArgument("controller_timeout", default_value="30"),
        OpaqueFunction(function=spawn_setup),
    ])
