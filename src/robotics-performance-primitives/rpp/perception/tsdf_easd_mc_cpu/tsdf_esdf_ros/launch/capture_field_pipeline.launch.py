# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Launch an unmasked multi-camera TSDF/ESDF capture pipeline."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Create the launch description for the unmasked TSDF/ESDF pipeline."""
    reference_frame = LaunchConfiguration('reference_frame_id')
    grid_frame = LaunchConfiguration('grid_frame_id')
    provider_epoch = LaunchConfiguration('provider_epoch')
    calibration_generation = LaunchConfiguration('calibration_generation')
    grid_nx = LaunchConfiguration('grid_nx')
    grid_ny = LaunchConfiguration('grid_ny')
    grid_nz = LaunchConfiguration('grid_nz')
    voxel_size_m = LaunchConfiguration('voxel_size_m')
    origin_x_m = LaunchConfiguration('origin_x_m')
    origin_y_m = LaunchConfiguration('origin_y_m')
    origin_z_m = LaunchConfiguration('origin_z_m')
    tsdf_truncation_distance_m = LaunchConfiguration(
        'tsdf_truncation_distance_m'
    )
    confirmed_multiview = LaunchConfiguration('confirmed_multiview')
    enable_field_visualization = LaunchConfiguration(
        'enable_field_visualization'
    )
    field_stream_log_level = LaunchConfiguration('field_stream_log_level')
    telemetry_period_ms = LaunchConfiguration('telemetry_period_ms')
    camera_ids = LaunchConfiguration('camera_ids')
    image_transport = LaunchConfiguration('image_transport')
    update_mode = LaunchConfiguration('update_mode')
    minimum_observation_count = LaunchConfiguration('minimum_observation_count')
    camera_qos_reliable = LaunchConfiguration('camera_qos_reliable')
    common_provider = {
        'camera_ids': camera_ids,
        'image_transport': image_transport,
        'update_mode': update_mode,
        'minimum_observation_count': minimum_observation_count,
        'camera_qos_reliable': camera_qos_reliable,
        'depth_image_topic_pattern': '/{camera_id}/aligned_depth_to_color/image_raw',
        'camera_info_topic_pattern': '/{camera_id}/color/camera_info',
        'depth_images_are_rectified': True,
        'reference_frame_id': reference_frame,
        'max_skew_ms': 200.0,
        'max_image_age_ms': 1000.0,
        'max_tf_age_ms': 500.0,
        'manifest_topic': 'snapshot/manifest',
        'queue_capacity': 4,
        'calibration_generation': calibration_generation,
        'provider_instance': 'camera_rig',
        'provider_instance_id': 1,
        'provider_epoch': provider_epoch,
        'telemetry_period_ms': telemetry_period_ms,
    }
    field_parameters = {
        'grid_nx': grid_nx,
        'grid_ny': grid_ny,
        'grid_nz': grid_nz,
        'voxel_size_m': voxel_size_m,
        'origin_x_m': origin_x_m,
        'origin_y_m': origin_y_m,
        'origin_z_m': origin_z_m,
        'grid_frame_id': grid_frame,
        'tsdf_truncation_distance_m': tsdf_truncation_distance_m,
        'confirmed_multiview': confirmed_multiview,
        'depth_scale_m': 0.001,
        'cache_generation': 1,
        'calibration_generation': calibration_generation,
        'max_tf_age_ms': 500.0,
        'manifest_topic': 'snapshot/manifest',
        'tsdf_topic': 'field/tsdf',
        'esdf_topic': 'field/esdf',
        'telemetry_period_ms': telemetry_period_ms,
    }
    style_manifest = (
        get_package_share_directory('tsdf_esdf_ros')
        + '/config/rviz_field_styles.yaml'
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            'camera_ids',
            default_value='[front_yn, front_yp, back_yn, back_yp]',
            description='YAML list of camera IDs to capture',
        ),
        DeclareLaunchArgument(
            'image_transport',
            default_value='shm',
            description='Camera depth input transport: shm or image',
        ),
        DeclareLaunchArgument(
            'update_mode',
            default_value='cohort',
            description='cohort or latest_available snapshot selection',
        ),
        DeclareLaunchArgument(
            'minimum_observation_count',
            default_value='1',
            description='minimum valid cameras required for a snapshot',
        ),
        DeclareLaunchArgument('camera_qos_reliable', default_value='false'),
        DeclareLaunchArgument(
            'reference_frame_id', default_value='base_link'
        ),
        DeclareLaunchArgument(
            'grid_frame_id', default_value='base_link'
        ),
        DeclareLaunchArgument('provider_epoch', default_value='1'),
        DeclareLaunchArgument('calibration_generation', default_value='1'),
        DeclareLaunchArgument('grid_nx', default_value='55'),
        DeclareLaunchArgument('grid_ny', default_value='80'),
        DeclareLaunchArgument('grid_nz', default_value='32'),
        DeclareLaunchArgument('voxel_size_m', default_value='0.02'),
        DeclareLaunchArgument('origin_x_m', default_value='-0.1'),
        DeclareLaunchArgument('origin_y_m', default_value='-0.8'),
        DeclareLaunchArgument('origin_z_m', default_value='-0.06'),
        DeclareLaunchArgument(
            'tsdf_truncation_distance_m', default_value='0.10'
        ),
        DeclareLaunchArgument('confirmed_multiview', default_value='false'),
        DeclareLaunchArgument(
            'enable_field_visualization', default_value='false'
        ),
        DeclareLaunchArgument('field_stream_log_level', default_value='info'),
        DeclareLaunchArgument('telemetry_period_ms', default_value='1000'),
        Node(
            package='tsdf_esdf_ros',
            executable='tsdf_esdf_snapshot_provider',
            name='tsdf_esdf_snapshot_provider',
            parameters=[common_provider],
            output='screen',
        ),
        Node(
            package='tsdf_esdf_ros',
            executable='tsdf_esdf_field_stream',
            name='tsdf_esdf_field_stream',
            parameters=[field_parameters],
            arguments=['--ros-args', '--log-level', field_stream_log_level],
            output='screen',
        ),
        Node(
            package='tsdf_esdf_ros',
            executable='tsdf_esdf_mesh_node',
            name='tsdf_esdf_mesh',
            parameters=[
                {
                    'tsdf_topic': 'field/tsdf',
                    'esdf_topic': 'field/esdf',
                    'mesh_topic': 'field/mesh',
                }
            ],
            output='screen',
        ),
        Node(
            package='tsdf_esdf_ros',
            executable='tsdf_esdf_esdf_consumer_node',
            name='tsdf_esdf_esdf_consumer',
            output='screen',
        ),
        Node(
            package='tsdf_esdf_ros',
            executable='tsdf_esdf_field_visualizer',
            name='tsdf_esdf_field_visualizer',
            parameters=[
                {
                    'tsdf_topic': 'field/tsdf',
                    'esdf_topic': 'field/esdf',
                    'marker_topic': 'field/markers',
                    'style_manifest': style_manifest,
                    'visualization_time_budget_ms': 50.0,
                    'show_voxels': True,
                    'show_observed_points': True,
                }
            ],
            condition=IfCondition(enable_field_visualization),
            output='screen',
        ),
    ])
