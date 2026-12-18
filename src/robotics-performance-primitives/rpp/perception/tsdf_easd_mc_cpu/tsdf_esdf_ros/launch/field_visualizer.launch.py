# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Launch the RViz marker visualizer for TSDF/ESDF field products."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """Create the launch description for the RViz field visualizer node."""
    style_manifest = (
        get_package_share_directory('tsdf_esdf_ros')
        + '/config/rviz_field_styles.yaml'
    )
    return LaunchDescription([
        Node(
            package='tsdf_esdf_ros',
            executable='tsdf_esdf_field_visualizer',
            name='tsdf_esdf_field_visualizer',
            parameters=[
                {
                    'tsdf_topic': 'field/tsdf',
                    'esdf_topic': 'field/esdf',
                    'marker_topic': 'field/markers',
                    'max_samples': 0,
                    'decimation': 1,
                    'visualization_time_budget_ms': 50.0,
                    'show_unseen': False,
                    'show_voxels': True,
                    'show_observed_points': True,
                    'style_manifest': style_manifest,
                }
            ],
            output='screen',
        )
    ])
