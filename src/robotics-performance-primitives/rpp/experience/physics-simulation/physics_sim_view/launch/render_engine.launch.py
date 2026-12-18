# Copyright (c) 2025 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""
Launch file for the render engine node.

This launch file starts the render engine with configurable backend and settings.

Usage:
    # Basic Pyrender offscreen rendering
    ros2 launch physics_sim_view render_engine.launch.py backend:=pyrender

    # SAPIEN Vulkan rasterizer (PBR, shadows), for high camera rates
    ros2 launch physics_sim_view render_engine.launch.py backend:=sapien

    # Interactive viewer window (SAPIEN backend): orbit, Ctrl+drag forces, contacts
    ros2 launch physics_sim_view render_engine.launch.py backend:=sapien show_gui:=true

    # With custom config
    ros2 launch physics_sim_view render_engine.launch.py \\
        backend:=pyrender \\
        config_file:=/path/to/scene.yaml
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # Get package share directory
    pkg_share = get_package_share_directory('physics_sim_view')
    
    # Default config file path
    default_config = os.path.join(pkg_share, 'config', 'render_engine_config.yaml')
    
    # Launch arguments
    backend_arg = DeclareLaunchArgument(
        'backend',
        default_value='auto',
        description=('Render backend: auto (sapien when a hardware Vulkan GPU is present, '
                     'else pyrender), pyrender or sapien'),
        choices=['auto', 'pyrender', 'sapien'],
    )
    
    config_file_arg = DeclareLaunchArgument(
        'config_file',
        default_value='',
        description='Path to YAML configuration file for cameras and scene',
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
    
    image_transport_arg = DeclareLaunchArgument(
        'image_transport',
        default_value='rclpy',
        description=("Image publisher: 'rclpy' (rclpy publishers) or 'native' "
                     "(rpp_render_publisher, rclcpp through image_transport)"),
        choices=['rclpy', 'native'],
    )
    color_transport_arg = DeclareLaunchArgument(
        'color_transport',
        default_value='raw',
        description="Color stream plugin for native sink: 'raw' or 'compressed'",
        choices=['raw', 'compressed'],
    )
    depth_transport_arg = DeclareLaunchArgument(
        'depth_transport',
        default_value='raw',
        description="Depth stream plugin for native sink: 'raw' or 'compressedDepth'",
        choices=['raw', 'compressedDepth'],
    )
    depth_format_arg = DeclareLaunchArgument(
        'depth_format',
        default_value='rvl',
        description="Codec for compressedDepth plugin: 'rvl' (default) or 'png'",
        choices=['rvl', 'png'],
    )
    render_rate_arg = DeclareLaunchArgument(
        'render_rate',
        default_value='30.0',
        description='Render rate in Hz for async mode',
    )
    
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation time',
    )
    
    # Interactive viewer arguments
    show_gui_arg = DeclareLaunchArgument(
        'show_gui',
        default_value='false',
        description=('Open the interactive viewer window (SAPIEN backend): orbit camera, '
                     'Ctrl+drag forces, contacts and collision meshes'),
        choices=['true', 'false'],
    )
    viewer_rate_arg = DeclareLaunchArgument(
        'viewer_rate',
        default_value='30.0',
        description='Viewer frames per second',
    )
    viewer_show_contacts_arg = DeclareLaunchArgument(
        'viewer_show_contacts',
        default_value='false',
        description='Show the contact overlay when the viewer opens',
        choices=['true', 'false'],
    )
    viewer_show_collisions_arg = DeclareLaunchArgument(
        'viewer_show_collisions',
        default_value='false',
        description='Show the collision-mesh overlay when the viewer opens',
        choices=['true', 'false'],
    )
    viewer_show_cameras_arg = DeclareLaunchArgument(
        'viewer_show_cameras',
        default_value='false',
        description='Show the camera frustums, publish rates and frames when the viewer opens',
        choices=['true', 'false'],
    )

    # Render engine node
    render_engine_node = Node(
        package='physics_sim_view',
        executable='render_engine_node',
        name='render_engine_node',
        output='screen',
        parameters=[{
            'backend': LaunchConfiguration('backend'),
            'config_file': LaunchConfiguration('config_file'),
            'simulation_state_topic': LaunchConfiguration('simulation_state_topic'),
            'render_mode': LaunchConfiguration('render_mode'),
            'render_rate': LaunchConfiguration('render_rate'),
            'image_transport': LaunchConfiguration('image_transport'),
            'color_transport': LaunchConfiguration('color_transport'),
            'depth_transport': LaunchConfiguration('depth_transport'),
            'depth_format': LaunchConfiguration('depth_format'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'show_gui': ParameterValue(LaunchConfiguration('show_gui'), value_type=bool),
            'viewer_rate': ParameterValue(LaunchConfiguration('viewer_rate'), value_type=float),
            'viewer_show_contacts': ParameterValue(LaunchConfiguration('viewer_show_contacts'),
                                                   value_type=bool),
            'viewer_show_collisions': ParameterValue(
                LaunchConfiguration('viewer_show_collisions'), value_type=bool),
            'viewer_show_cameras': ParameterValue(LaunchConfiguration('viewer_show_cameras'),
                                                  value_type=bool),
        }],
    )
    
    return LaunchDescription([
        backend_arg,
        config_file_arg,
        simulation_state_topic_arg,
        render_mode_arg,
        image_transport_arg,
        color_transport_arg,
        depth_transport_arg,
        depth_format_arg,
        render_rate_arg,
        use_sim_time_arg,
        show_gui_arg,
        viewer_rate_arg,
        viewer_show_contacts_arg,
        viewer_show_collisions_arg,
        viewer_show_cameras_arg,
        render_engine_node,
    ])
