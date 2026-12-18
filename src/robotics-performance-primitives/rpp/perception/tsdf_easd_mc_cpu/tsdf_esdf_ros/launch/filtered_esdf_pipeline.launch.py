# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Launch multi-camera TSDF, optional robot masking, filtered ESDF, and RViz cloud."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _robot_mask_nodes(context):
    """Build robot geometry mask nodes when a robot description is provided."""
    start_mode = LaunchConfiguration('start_robot_mask').perform(context).strip().lower()
    if start_mode not in ('auto', 'true', 'false'):
        raise ValueError("start_robot_mask must be 'auto', 'true', or 'false'")
    if start_mode == 'false':
        return []

    description_file = LaunchConfiguration('robot_description_file').perform(context).strip()
    description_pkg = LaunchConfiguration('robot_description_pkg').perform(context).strip()
    if not description_file:
        if start_mode == 'true':
            raise ValueError(
                "robot_description_file must be provided when start_robot_mask is 'true'"
            )
        return []

    if description_pkg and not Path(description_file).is_absolute():
        resolved_path = str(
            Path(get_package_share_directory(description_pkg)) / description_file
        )
    else:
        resolved_path = description_file

    robot_description = ParameterValue(
        Command(
            [
                FindExecutable(name='xacro'),
                ' ',
                resolved_path,
                ' prefix:=',
                LaunchConfiguration('tf_prefix'),
                ' is_simulation:=',
                LaunchConfiguration('is_simulation'),
                ' use_upstream_franka:=',
                LaunchConfiguration('use_upstream_franka'),
            ]
        ),
        value_type=str,
    )
    config_file = LaunchConfiguration('config_file')
    use_sim_time = LaunchConfiguration('use_sim_time')

    return [
        Node(
            package='rpp_robot_geometry_mask',
            executable='robot_geometry_mask_node',
            name='robot_geometry_mask',
            parameters=[
                config_file,
                {
                    'robot_description': robot_description,
                    'use_sim_time': use_sim_time,
                },
            ],
            output='screen',
        ),
        Node(
            package='rpp_robot_geometry_mask',
            executable='robot_geometry_mask_visualizer',
            name='robot_geometry_mask_visualizer',
            parameters=[
                {
                    'input_topic': '/robot_geometry/filtered_mask',
                    'output_topic': '/robot_geometry/filtered_mask_points',
                    'bounds_topic': '/robot_geometry/filtered_mask_bounds',
                }
            ],
            output='screen',
        ),
    ]


def generate_launch_description():
    """Create the launch description for the filtered TSDF/ESDF pipeline."""
    package_share = get_package_share_directory('tsdf_esdf_ros')
    config_file = LaunchConfiguration('config_file')

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'config_file',
                default_value=f'{package_share}/config/filtered_esdf_pipeline.yaml',
                description='Complete filtered ESDF pipeline configuration',
            ),
            DeclareLaunchArgument(
                'camera_ids',
                default_value='[front_yn, back_yn, front_yp, back_yp]',
                description='YAML list of camera IDs to capture',
            ),
            DeclareLaunchArgument(
                'depth_image_topic_pattern',
                default_value='/{camera_id}/aligned_depth_to_color/image_raw',
                description=(
                    'Depth image topic pattern containing {camera_id}, used '
                    'when image_transport is image'
                ),
            ),
            DeclareLaunchArgument(
                'image_transport',
                default_value='shm',
                description=(
                    'Camera depth input transport for the snapshot provider: '
                    'shm or image'
                ),
            ),
            DeclareLaunchArgument(
                'depth_shm_region_topic_pattern',
                default_value='/{camera_id}/aligned_depth_to_color/shm/region',
                description='Depth SHM region topic pattern containing {camera_id}',
            ),
            DeclareLaunchArgument(
                'depth_shm_frame_topic_pattern',
                default_value='/{camera_id}/aligned_depth_to_color/shm/frame',
                description='Depth SHM frame topic pattern containing {camera_id}',
            ),
            DeclareLaunchArgument(
                'camera_info_topic_pattern',
                default_value='/{camera_id}/color/camera_info',
                description='Camera info topic pattern containing {camera_id}',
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
            DeclareLaunchArgument(
                'camera_qos_reliable',
                default_value='false',
                description='Use reliable QoS for camera images and camera info',
            ),
            DeclareLaunchArgument(
                'telemetry_period_ms',
                default_value='1000',
                description='INFO telemetry interval for provider and field stream',
            ),
            DeclareLaunchArgument(
                'mesh_log_level',
                default_value='info',
                description='Logger level for mesh extraction output',
            ),
            DeclareLaunchArgument(
                'start_robot_mask',
                default_value='auto',
                description=(
                    'Start robot geometry mask nodes: auto (when '
                    'robot_description_file is set), true, or false'
                ),
            ),
            DeclareLaunchArgument(
                'robot_description_pkg',
                default_value='',
                description=(
                    'Optional ROS package containing robot_description_file '
                    'when given as a relative path'
                ),
            ),
            DeclareLaunchArgument(
                'robot_description_file',
                default_value='',
                description=(
                    'Path to robot URDF/xacro file (absolute or relative to '
                    'robot_description_pkg); empty disables launching mask nodes'
                ),
            ),
            DeclareLaunchArgument('tf_prefix', default_value=''),
            DeclareLaunchArgument('is_simulation', default_value='false'),
            DeclareLaunchArgument(
                'use_upstream_franka', default_value='false'
            ),
            DeclareLaunchArgument('use_sim_time', default_value='false'),
            DeclareLaunchArgument(
                'start_mesh',
                default_value='true',
                description='Start ESDF mesh extraction',
            ),
            DeclareLaunchArgument('start_rviz', default_value='false'),
            DeclareLaunchArgument(
                'rviz_config',
                default_value=f'{package_share}/rviz/filtered_esdf_pipeline.rviz',
            ),
            OpaqueFunction(function=_robot_mask_nodes),
            Node(
                package='tsdf_esdf_ros',
                executable='tsdf_esdf_snapshot_provider',
                name='tsdf_esdf_snapshot_provider',
                parameters=[
                    config_file,
                    {
                        'camera_ids': LaunchConfiguration('camera_ids'),
                        'depth_image_topic_pattern': LaunchConfiguration(
                            'depth_image_topic_pattern'
                        ),
                        'image_transport': LaunchConfiguration(
                            'image_transport'
                        ),
                        'depth_shm_region_topic_pattern': LaunchConfiguration(
                            'depth_shm_region_topic_pattern'
                        ),
                        'depth_shm_frame_topic_pattern': LaunchConfiguration(
                            'depth_shm_frame_topic_pattern'
                        ),
                        'camera_info_topic_pattern': LaunchConfiguration(
                            'camera_info_topic_pattern'
                        ),
                        'update_mode': LaunchConfiguration('update_mode'),
                        'minimum_observation_count': LaunchConfiguration(
                            'minimum_observation_count'
                        ),
                        'camera_qos_reliable': ParameterValue(
                            LaunchConfiguration('camera_qos_reliable'),
                            value_type=bool,
                        ),
                        'telemetry_period_ms': LaunchConfiguration(
                            'telemetry_period_ms'
                        ),
                        'use_sim_time': LaunchConfiguration('use_sim_time'),
                    },
                ],
                output='screen',
            ),
            Node(
                package='tsdf_esdf_ros',
                executable='tsdf_esdf_field_stream',
                name='tsdf_esdf_field_stream',
                parameters=[
                    config_file,
                    {'use_sim_time': LaunchConfiguration('use_sim_time')},
                ],
                output='screen',
            ),
            Node(
                package='tsdf_esdf_ros',
                executable='tsdf_esdf_mesh_node',
                name='tsdf_esdf_mesh',
                parameters=[
                    config_file,
                    {'use_sim_time': LaunchConfiguration('use_sim_time')},
                ],
                arguments=[
                    '--ros-args',
                    '--log-level',
                    LaunchConfiguration('mesh_log_level'),
                ],
                condition=IfCondition(LaunchConfiguration('start_mesh')),
                output='screen',
            ),
            Node(
                package='tsdf_esdf_ros',
                executable='tsdf_esdf_point_cloud',
                name='tsdf_esdf_point_cloud',
                parameters=[
                    config_file,
                    {'use_sim_time': LaunchConfiguration('use_sim_time')},
                ],
                output='screen',
            ),
            Node(
                package='rviz2',
                executable='rviz2',
                name='filtered_esdf_rviz',
                arguments=['-d', LaunchConfiguration('rviz_config')],
                condition=IfCondition(LaunchConfiguration('start_rviz')),
                parameters=[
                    {'use_sim_time': LaunchConfiguration('use_sim_time')}
                ],
                output='screen',
            ),
        ]
    )
