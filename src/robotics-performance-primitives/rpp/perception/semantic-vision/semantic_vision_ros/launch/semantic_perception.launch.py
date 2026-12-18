# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Launch multi-camera semantic inference, surflet geometry, and object tracking."""

import os
from pathlib import Path
import re
from typing import List

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue


DEFAULT_CAMERAS = tuple(
    camera
    for camera in os.environ.get(
        'SEMANTIC_VISION_CAMERAS', 'back_yn,front_yn,front_yp,back_yp'
    ).split(',')
    if camera
)
CAMERA_ROLE_PATTERN = re.compile(r'^[a-z][a-z0-9_]*$')


def parse_camera_names(raw_names: str) -> List[str]:
    """Validate and split a comma-separated list of camera role names."""
    cameras = [name.strip() for name in raw_names.split(',') if name.strip()]
    if (
        not cameras
        or len(set(cameras)) != len(cameras)
        or any(not CAMERA_ROLE_PATTERN.fullmatch(name) for name in cameras)
    ):
        raise ValueError(
            'camera_names must contain unique comma-separated camera roles'
        )
    return cameras


def _camera_topics(suffix: str, cameras: List[str]) -> List[str]:
    return [f'/{camera}/{suffix}' for camera in cameras]


def _geometry_node(
    camera: str,
    rgb_encoding: LaunchConfiguration,
    rgb_reliable: LaunchConfiguration,
    depth_stream: LaunchConfiguration,
    image_transport: LaunchConfiguration,
    depth_image_transport: LaunchConfiguration,
) -> Node:
    return Node(
        package='semantic_vision_ros',
        executable='semantic_surflet_node',
        name=f'{camera}_semantic_surflet_node',
        output='screen',
        parameters=[{
            'stream_id': camera,
            'rgb_topic': f'/{camera}/color/image_raw',
            'rgb_encoding': rgb_encoding,
            'rgb_reliable': ParameterValue(rgb_reliable, value_type=bool),
            'image_transport': ParameterValue(image_transport, value_type=str),
            'depth_image_transport': ParameterValue(
                depth_image_transport, value_type=str
            ),
            'depth_topic': ['/', camera, '/', depth_stream, '/image_raw'],
            'camera_info_topic': f'/{camera}/color/camera_info',
            'instances_topic': f'/{camera}/vision_instances',
            'output_topic': f'/{camera}/semantic_surflets',
            'depth_scale_m': 0.001,
            'max_depth_skew_ms': 50.0,
            'image_cache_frames': 32,
            'image_border_margin_pixels': 3,
            'minimum_surface_area_m2': 0.0015,
            'minimum_component_surface_area_m2': 0.0005,
            'continuity_absolute_floor_m': 0.01,
            'continuity_inverse_depth_jump_m_inv': 0.02,
            'graph_erosion_layers': 2,
            'graph_maximum_depth_jump_mm': 10,
            'minimum_component_points': 16,
            'pca_normal_observability_ratio': 0.08,
            'pca_degeneracy_ratio': 0.08,
        }],
    )


def _visualizer_node(
    camera: str,
    mesh_grid_stride: LaunchConfiguration,
    enable_visualizer: LaunchConfiguration,
) -> Node:
    prefix = f'/{camera}'
    return Node(
        package='semantic_vision_ros',
        executable='semantic_surflet_visualizer',
        name=f'{camera}_semantic_surflet_visualizer',
        output='screen',
        condition=IfCondition(enable_visualizer),
        parameters=[{
            'input_topic': f'{prefix}/semantic_surflets',
            'axes_marker_topic': f'{prefix}/semantic_surflet_axes',
            'ray_marker_topic': f'{prefix}/semantic_surflet_rays',
            'label_marker_topic': f'{prefix}/semantic_surflet_labels',
            'mesh_marker_topic': f'{prefix}/semantic_surflet_meshes',
            'coarse_mesh_marker_topic': (
                f'{prefix}/semantic_surflet_meshes_coarse'
            ),
            'aabb_marker_topic': f'{prefix}/semantic_surflet_aabbs',
            'obb_marker_topic': f'{prefix}/semantic_surflet_obbs',
            'centers_marker_topic': f'{prefix}/semantic_surflet_centers',
            'mask_image_topic': f'{prefix}/semantic_mask/image',
            'mask_camera_info_topic': f'{prefix}/semantic_mask/camera_info',
            'source_image_topic': f'{prefix}/color/image_raw',
            'rejection_image_topic': (
                f'{prefix}/semantic_surflet_rejection/image'
            ),
            'mask_overlay_alpha': 180,
            'rejection_overlay_alpha': 0.55,
            'rejection_source_alpha': 0.10,
            'publish_debug_topics': True,
            'marker_lifetime_s': 2.0,
            'mesh_marker_lifetime_s': 5.0,
            'mesh_grid_stride': ParameterValue(
                mesh_grid_stride, value_type=int
            ),
            'axis_length_m': 0.045,
            'axis_line_width_scale': 0.25,
            'camera_ray_line_width': 0.0005,
            'camera_ray_dash_length_m': 0.010,
            'camera_ray_gap_length_m': 0.005,
            'accepted_aabb_dash_length_m': 0.002,
            'accepted_aabb_gap_length_m': 0.001,
            'publish_diagnostic_tf': False,
        }],
    )


def _launch_nodes(context: LaunchContext) -> List[Node]:
    cameras = parse_camera_names(
        LaunchConfiguration('camera_names').perform(context)
    )
    package_share = Path(get_package_share_directory('semantic_vision_ros'))
    default_config = str(package_share / 'config' / 'default.yaml')
    default_class_manifest = str(
        package_share / 'config' / 'class_manifests' / 'coco80_robot_grasp.yaml'
    )
    rviz_config = str(
        package_share / 'config' / 'multiview_semantic_surflet_fusion.rviz'
    )

    rgb_encoding = LaunchConfiguration('rgb_encoding')
    rgb_reliable = LaunchConfiguration('rgb_reliable')
    depth_stream = LaunchConfiguration('depth_stream')
    image_transport = LaunchConfiguration('image_transport')
    depth_image_transport = LaunchConfiguration('depth_image_transport')
    mesh_grid_stride = LaunchConfiguration('mesh_grid_stride')
    enable_visualizer = LaunchConfiguration('enable_visualizer')
    base_frame_id = LaunchConfiguration('base_frame_id')

    inference = Node(
        package='semantic_vision_ros',
        executable='vision_infer_node',
        name='semantic_vision_infer',
        # Explicit namespace ensures overrides apply under the node name instead
        # of losing to node-specific keys in default.yaml.
        namespace='/',
        output='screen',
        parameters=[default_config, {
            'models_dir': LaunchConfiguration('models_dir'),
            'openvino_cache_dir': LaunchConfiguration('openvino_cache_dir'),
            'class_manifest_path': default_class_manifest,
            'stream_ids': cameras,
            'input_topics': _camera_topics('color/image_raw', cameras),
            'image_transport': ParameterValue(image_transport, value_type=str),
            'output_topics': _camera_topics('vision_instances', cameras),
            'model_size': ParameterValue(
                LaunchConfiguration('model_size'), value_type=str
            ),
            'precision': LaunchConfiguration('precision'),
            'device': LaunchConfiguration('device'),
            'imgsz': ParameterValue(
                LaunchConfiguration('imgsz'), value_type=int
            ),
            'rgb_encoding': rgb_encoding,
            'rgb_reliable': ParameterValue(rgb_reliable, value_type=bool),
            'source_profile': LaunchConfiguration('source_profile'),
            'source_subsampling_factor': ParameterValue(
                LaunchConfiguration('source_subsampling_factor'),
                value_type=int,
            ),
            'scheduling_policy': 'fresh_round_robin',
        }],
    )

    fusion = Node(
        package='semantic_vision_ros',
        executable='multiview_semantic_surflet_fusion_node',
        name='multiview_semantic_surflet_fusion_node',
        output='screen',
        parameters=[{
            'base_frame_id': base_frame_id,
            'camera_ids': cameras,
            'surflet_topics': _camera_topics('semantic_surflets', cameras),
            'cohort_wait_timeout_ms': ParameterValue(
                LaunchConfiguration('cohort_wait_timeout_ms'), value_type=int
            ),
            'camera_expiry_minimum_ms': ParameterValue(
                LaunchConfiguration('camera_expiry_minimum_ms'), value_type=int
            ),
            'stability_ms': ParameterValue(
                LaunchConfiguration('stability_ms'), value_type=int
            ),
            'track_confirmation_observations': ParameterValue(
                LaunchConfiguration('track_confirmation_observations'),
                value_type=int,
            ),
            'track_max_match_distance_m': ParameterValue(
                LaunchConfiguration('track_max_match_distance_m'),
                value_type=float,
            ),
            'track_coast_timeout_ms': ParameterValue(
                LaunchConfiguration('track_coast_timeout_ms'), value_type=int
            ),
            'publish_debug_topics': ParameterValue(
                LaunchConfiguration('publish_debug_topics'), value_type=bool
            ),
            'publish_unknown_hypotheses': ParameterValue(
                LaunchConfiguration('publish_unknown_hypotheses'),
                value_type=bool,
            ),
        }],
    )

    nodes: List[Node] = [inference]
    for camera in cameras:
        nodes.extend([
            _geometry_node(
                camera,
                rgb_encoding,
                rgb_reliable,
                depth_stream,
                image_transport,
                depth_image_transport,
            ),
            _visualizer_node(camera, mesh_grid_stride, enable_visualizer),
        ])
    nodes.extend([
        fusion,
        Node(
            package='rviz2',
            executable='rviz2',
            name='semantic_perception_rviz',
            arguments=['-d', rviz_config, '-f', base_frame_id],
            output='screen',
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
    return nodes


def generate_launch_description() -> LaunchDescription:
    """Create the multi-camera semantic perception pipeline launch description."""
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        SetParameter(
            name='use_sim_time',
            value=ParameterValue(
                LaunchConfiguration('use_sim_time'), value_type=bool
            ),
        ),
        DeclareLaunchArgument(
            'camera_names', default_value=','.join(DEFAULT_CAMERAS)
        ),
        DeclareLaunchArgument(
            'models_dir',
            default_value=EnvironmentVariable(
                'SEMANTIC_VISION_MODELS_DIR', default_value=''
            ),
        ),
        DeclareLaunchArgument(
            'openvino_cache_dir',
            default_value=EnvironmentVariable(
                'SEMANTIC_VISION_OPENVINO_CACHE_DIR', default_value=''
            ),
        ),
        DeclareLaunchArgument('base_frame_id', default_value='base_link'),
        DeclareLaunchArgument('model_size', default_value='large'),
        DeclareLaunchArgument('precision', default_value='fp16'),
        DeclareLaunchArgument('device', default_value='GPU'),
        DeclareLaunchArgument('imgsz', default_value='1280'),
        DeclareLaunchArgument('rgb_encoding', default_value='rgb8'),
        DeclareLaunchArgument('rgb_reliable', default_value='false'),
        DeclareLaunchArgument(
            'depth_stream', default_value='aligned_depth_to_color'
        ),
        DeclareLaunchArgument('image_transport', default_value='shm'),
        DeclareLaunchArgument('depth_image_transport', default_value=''),
        DeclareLaunchArgument('source_profile', default_value='848x480x15'),
        DeclareLaunchArgument('source_subsampling_factor', default_value='1'),
        DeclareLaunchArgument('mesh_grid_stride', default_value='2'),
        DeclareLaunchArgument('cohort_wait_timeout_ms', default_value='5000'),
        DeclareLaunchArgument(
            'camera_expiry_minimum_ms', default_value='5000'
        ),
        DeclareLaunchArgument('stability_ms', default_value='1000'),
        DeclareLaunchArgument(
            'track_confirmation_observations', default_value='2'
        ),
        DeclareLaunchArgument(
            'track_max_match_distance_m', default_value='0.20'
        ),
        DeclareLaunchArgument('track_coast_timeout_ms', default_value='3000'),
        DeclareLaunchArgument('publish_debug_topics', default_value='true'),
        DeclareLaunchArgument(
            'publish_unknown_hypotheses', default_value='true'
        ),
        DeclareLaunchArgument('enable_visualizer', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        OpaqueFunction(function=_launch_nodes),
    ])
