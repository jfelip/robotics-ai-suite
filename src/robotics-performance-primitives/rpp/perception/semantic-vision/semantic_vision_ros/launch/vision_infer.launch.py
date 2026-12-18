# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Launch a standalone semantic vision inference node."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    """Create the standalone vision_infer_node launch description."""
    package_share = Path(get_package_share_directory('semantic_vision_ros'))
    cfg = str(package_share / 'config' / 'default.yaml')
    default_class_manifest = str(
        package_share / 'config' / 'class_manifests' / 'coco80_robot_grasp.yaml'
    )
    models_dir = LaunchConfiguration('models_dir')
    openvino_cache_dir = LaunchConfiguration('openvino_cache_dir')
    node_name = LaunchConfiguration('node_name')
    class_manifest_path = LaunchConfiguration('class_manifest_path')
    input_topic = LaunchConfiguration('input_topic')
    output_topic = LaunchConfiguration('output_topic')
    stream_id = LaunchConfiguration('stream_id')
    image_transport = LaunchConfiguration('image_transport')
    model_size = LaunchConfiguration('model_size')
    precision = LaunchConfiguration('precision')
    device = LaunchConfiguration('device')
    allow_cpu_fallback = LaunchConfiguration('allow_cpu_fallback')
    imgsz = LaunchConfiguration('imgsz')
    mask_erosion_pixels = LaunchConfiguration('mask_erosion_pixels')
    minimum_inference_interval_ms = LaunchConfiguration(
        'minimum_inference_interval_ms'
    )
    processing_enabled = LaunchConfiguration('processing_enabled')
    confidence_threshold = LaunchConfiguration('confidence_threshold')

    return LaunchDescription([
        DeclareLaunchArgument(
            'models_dir',
            default_value=EnvironmentVariable(
                'SEMANTIC_VISION_MODELS_DIR',
                default_value='',
            ),
            description='Directory containing YOLO26 OpenVINO model artifacts',
        ),
        DeclareLaunchArgument(
            'openvino_cache_dir',
            default_value=EnvironmentVariable(
                'SEMANTIC_VISION_OPENVINO_CACHE_DIR',
                default_value='',
            ),
            description='Persistent OpenVINO model compilation cache directory',
        ),
        DeclareLaunchArgument(
            'node_name',
            default_value='semantic_vision_infer',
        ),
        DeclareLaunchArgument(
            'class_manifest_path',
            default_value=default_class_manifest,
            description='Authoritative model class manifest',
        ),
        DeclareLaunchArgument(
            'input_topic',
            default_value='',
            description='RGB input topic for the configured stream_id',
        ),
        DeclareLaunchArgument(
            'output_topic',
            default_value='',
            description='VisionInstanceArray output topic for stream_id',
        ),
        DeclareLaunchArgument(
            'stream_id',
            default_value='',
            description='Stream identifier for single-camera inference',
        ),
        DeclareLaunchArgument('image_transport', default_value='shm'),
        DeclareLaunchArgument('model_size', default_value='nano'),
        DeclareLaunchArgument('precision', default_value='fp16'),
        DeclareLaunchArgument('device', default_value='CPU'),
        DeclareLaunchArgument('allow_cpu_fallback', default_value='false'),
        DeclareLaunchArgument('imgsz', default_value='640'),
        DeclareLaunchArgument('mask_erosion_pixels', default_value='0'),
        DeclareLaunchArgument(
            'minimum_inference_interval_ms',
            default_value='0',
        ),
        DeclareLaunchArgument('processing_enabled', default_value='true'),
        DeclareLaunchArgument('confidence_threshold', default_value='0.25'),
        Node(
            package='semantic_vision_ros',
            executable='vision_infer_node',
            name=node_name,
            output='screen',
            parameters=[
                cfg,
                {
                    'models_dir': models_dir,
                    'openvino_cache_dir': openvino_cache_dir,
                    'class_manifest_path': class_manifest_path,
                    'input_topic': input_topic,
                    'output_topic': output_topic,
                    'stream_id': stream_id,
                    'image_transport': ParameterValue(
                        image_transport, value_type=str
                    ),
                    'model_size': ParameterValue(model_size, value_type=str),
                    'precision': precision,
                    'device': device,
                    'allow_cpu_fallback': ParameterValue(
                        allow_cpu_fallback, value_type=bool
                    ),
                    'imgsz': ParameterValue(imgsz, value_type=int),
                    'mask_erosion_pixels': ParameterValue(
                        mask_erosion_pixels, value_type=int
                    ),
                    'minimum_inference_interval_ms': ParameterValue(
                        minimum_inference_interval_ms, value_type=int
                    ),
                    'processing_enabled': ParameterValue(
                        processing_enabled, value_type=bool
                    ),
                    'confidence_threshold': ParameterValue(
                        confidence_threshold, value_type=float
                    ),
                },
            ],
        ),
    ])
