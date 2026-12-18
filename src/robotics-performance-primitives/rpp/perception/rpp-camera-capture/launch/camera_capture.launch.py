# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Launch the USB camera capture node."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _launch_capture(context) -> list[Node]:
    config = LaunchConfiguration('camera_config').perform(context)
    parameters = [config] if config else []
    parameters.append({
        'publish_image_raw': ParameterValue(
            LaunchConfiguration('publish_image_raw'), value_type=bool,
        ),
    })
    return [Node(
        package='rpp_camera_capture',
        executable='camera_capture_node',
        name='camera_capture',
        namespace=LaunchConfiguration('namespace'),
        output='screen',
        parameters=parameters,
    )]


def generate_launch_description() -> LaunchDescription:
    """Return the include-ready launch description for USB camera capture."""
    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace',
            default_value='cameras',
            description="Namespace for the node's topics and services.",
        ),
        DeclareLaunchArgument(
            'camera_config',
            default_value='',
            description='Path to a ROS 2 YAML parameters file for the USB cameras.',
        ),
        DeclareLaunchArgument(
            'publish_image_raw',
            default_value='true',
            description='Publish sensor_msgs/Image topics when subscribers exist.',
        ),
        OpaqueFunction(function=_launch_capture),
    ])
