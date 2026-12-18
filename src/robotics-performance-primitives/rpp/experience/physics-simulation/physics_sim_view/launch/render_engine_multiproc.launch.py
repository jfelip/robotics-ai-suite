# Copyright (c) 2025 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""
Launch file for the multi-process render engine launcher.

This launch file starts the render engine launcher which spawns one render
process per camera for parallel rendering.

Usage:
    # Basic usage
    ros2 launch physics_sim_view render_engine_multiproc.launch.py \\
        config_file:=/path/to/scene.yaml

    # With custom settings
    ros2 launch physics_sim_view render_engine_multiproc.launch.py \\
        config_file:=/path/to/scene.yaml \\
        backend:=pyrender \\
        enable_telemetry:=false
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # Get package share directory
    pkg_share = get_package_share_directory('physics_sim_view')
    
    # Launch arguments
    config_file_arg = DeclareLaunchArgument(
        'config_file',
        default_value='',
        description='Path to YAML configuration file with cameras and scene',
    )
    
    backend_arg = DeclareLaunchArgument(
        'backend',
        default_value='auto',
        description=('Render backend: auto (sapien when a hardware Vulkan GPU is present, '
                     'else pyrender), pyrender or sapien'),
        choices=['auto', 'pyrender', 'sapien'],
    )
    
    simulation_state_topic_arg = DeclareLaunchArgument(
        'simulation_state_topic',
        default_value='/simulation_state',
        description='Topic name for SimulationState messages',
    )
    
    render_mode_arg = DeclareLaunchArgument(
        'render_mode',
        default_value='async',
        description='Render mode: sync (render on state update) or async (fixed rate)',
        choices=['sync', 'async'],
    )
    
    render_rate_arg = DeclareLaunchArgument(
        'render_rate',
        default_value='30.0',
        description='Render rate in Hz for async mode',
    )
    
    enable_telemetry_arg = DeclareLaunchArgument(
        'enable_telemetry',
        default_value='true',
        description='Enable telemetry logging for each camera process',
    )
    
    restart_on_crash_arg = DeclareLaunchArgument(
        'restart_on_crash',
        default_value='true',
        description='Automatically restart crashed camera processes',
    )
    
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation time',
    )
    
    camera_filter_arg = DeclareLaunchArgument(
        'camera_filter',
        default_value='',
        description='Comma-separated list of camera names to spawn (empty = all cameras)',
    )
    
    # Render engine launcher node
    launcher_node = Node(
        package='physics_sim_view',
        executable='render_engine_launcher',
        name='render_engine_launcher',
        output='screen',
        parameters=[{
            'config_file': LaunchConfiguration('config_file'),
            'backend': LaunchConfiguration('backend'),
            'simulation_state_topic': LaunchConfiguration('simulation_state_topic'),
            'render_mode': LaunchConfiguration('render_mode'),
            'render_rate': LaunchConfiguration('render_rate'),
            'enable_telemetry': LaunchConfiguration('enable_telemetry'),
            'restart_on_crash': LaunchConfiguration('restart_on_crash'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'camera_filter': LaunchConfiguration('camera_filter'),
        }],
    )
    
    return LaunchDescription([
        config_file_arg,
        backend_arg,
        simulation_state_topic_arg,
        render_mode_arg,
        render_rate_arg,
        enable_telemetry_arg,
        restart_on_crash_arg,
        use_sim_time_arg,
        camera_filter_arg,
        launcher_node,
    ])
