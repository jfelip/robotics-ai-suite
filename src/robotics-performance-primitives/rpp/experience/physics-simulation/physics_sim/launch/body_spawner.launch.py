# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Declare launch parameters
    sim_prefix_arg = DeclareLaunchArgument("sim_prefix")
    config_file_arg = DeclareLaunchArgument("config_file")

    # Start the spawner node
    spawner_node = Node(
            package='physics_sim',
            executable='BodySpawner.py',
            name=[LaunchConfiguration('sim_prefix'), "_spawner"],
            parameters=[{"config_file": LaunchConfiguration('config_file'),
                         "service_name": [LaunchConfiguration('sim_prefix'), "/add_body"],
                         "cam_service_name": [LaunchConfiguration('sim_prefix'), "/set_camera"],
                         "joints_service_name": [LaunchConfiguration('sim_prefix'), "/set_body_joints"],
                         "build_service_name": [LaunchConfiguration('sim_prefix'), "/build"],
                         "use_sim_time": True,
                         }]
        )

    return LaunchDescription([sim_prefix_arg,
                              config_file_arg,
                              spawner_node])
