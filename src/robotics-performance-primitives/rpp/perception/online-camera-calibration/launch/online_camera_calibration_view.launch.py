# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""
Open RViz on the calibration of the cameras in a calibration YAML file.

The view shows TF, the reference tags and one debug overlay per enabled camera,
with the configured base frame as the fixed frame.
"""

from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

DEFAULT_OVERLAY_PREFIX = '/online_camera_calibration/debug'


def rviz_config(template: dict, calibration: dict) -> dict:
    """Return the RViz template with the base frame and one overlay per enabled camera."""
    config = dict(template)
    manager = config['Visualization Manager']
    manager['Global Options']['Fixed Frame'] = calibration['base_frame_id']
    overlay = calibration.get('overlay', {})
    prefix = overlay.get('topic_prefix', DEFAULT_OVERLAY_PREFIX)
    if overlay.get('enabled', True):
        for camera in calibration['cameras']:
            if not camera.get('enabled', True):
                continue
            manager['Displays'].append({
                'Class': 'rviz_default_plugins/Image',
                'Enabled': True,
                'Name': f"{camera['name']} overlay",
                'Topic': f"{prefix}/{camera['name']}",
                'Queue Size': 2,
                'Normalize Range': True,
            })
    return config


def launch_rviz(context: LaunchContext) -> list:
    """Write the RViz config for the calibration file and start RViz with it."""
    share = Path(get_package_share_directory('online_camera_calibration'))
    template = yaml.safe_load((share / 'config' / 'online_camera_calibration.rviz').read_text())
    calibration_path = Path(LaunchConfiguration('config').perform(context))
    calibration = yaml.safe_load(calibration_path.read_text())
    with tempfile.NamedTemporaryFile(
            'w', prefix='online_camera_calibration_', suffix='.rviz', delete=False) as output:
        yaml.safe_dump(rviz_config(template, calibration), output, sort_keys=False)
    return [Node(
        package='rviz2',
        executable='rviz2',
        name='online_camera_calibration_rviz',
        arguments=['-d', output.name],
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
        output='screen',
    )]


def generate_launch_description() -> LaunchDescription:
    """Declare the config and use_sim_time arguments and open RViz."""
    share = Path(get_package_share_directory('online_camera_calibration'))
    default_config = str(share / 'config' / 'online_camera_calibration.yaml')
    return LaunchDescription([
        DeclareLaunchArgument(
            'config', default_value=default_config,
            description='Calibration YAML file whose cameras and base frame are shown.'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use the /clock topic as the ROS time source.'),
        OpaqueFunction(function=launch_rviz),
    ])
