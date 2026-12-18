# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Simulated scene standing in for the Panda UMI physics world and cameras.

Starts the physics simulator, rendered cameras, pole-camera optical transforms,
and (when ``camera_transport:=shm``) shared-memory camera streams. Simulated
``ros2_control``, ``robot_state_publisher``, and ``sim_gripper_bridge`` run in
``sim_control.launch.py`` (the ``robot-hardware`` service) so the simulator and
robot control stack can live in separate containers or on separate hosts:

* ``/physics_sim/panda_umi/{arm,gripper}/joint_states`` and command topics;
* ``/clock``;
* ``/<role>/color/image_raw`` and ``/<role>/aligned_depth_to_color/image_raw``
  with their ``camera_info`` topics (or compressed equivalents);
* ``/<role>/color/shm/*`` and ``/<role>/aligned_depth_to_color/shm/*``, written in the
  shared-memory camera format when ``camera_transport:=shm``;
* the fixed ``<role>_link`` -> ``<role>_color_optical_frame`` transform of each pole
  camera, as the camera driver publishes it. Online calibration publishes
  ``<role>_link`` itself, as on the real robot.
"""

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.actions import OpaqueFunction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

DEFAULT_CAMERAS = 'back_yn,front_yn,back_yp,front_yp'
# camera_link -> color_optical_frame of urdf/objects/pole_with_cam_macro.xacro; the
# calibrated <role>_link is the camera_link.
POLE_OPTICAL_OFFSET = ('0.0115', '0', '0')
POLE_OPTICAL_RPY = ('-1.5707963267948966', '0', '-1.5707963267948966')


def _optical_transforms(roles):
    """Static <role>_link -> <role>_color_optical_frame transforms for all pole cameras."""
    x, y, z = POLE_OPTICAL_OFFSET
    roll, pitch, yaw = POLE_OPTICAL_RPY
    return [
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name=f'{role}_optical_tf', output='log',
            arguments=['--x', x, '--y', y, '--z', z, '--roll', roll, '--pitch', pitch,
                       '--yaw', yaw, '--frame-id', f'{role}_link',
                       '--child-frame-id', f'{role}_color_optical_frame'],
        )
        for role in roles
    ]


def _camera_streams(context):
    """Launch optical TFs always, and SHM bridges only when camera_transport is 'shm'."""
    share = get_package_share_directory('panda_umi_description')
    roles = [role.strip() for role in
             LaunchConfiguration('cameras').perform(context).split(',') if role.strip()]
    transport = LaunchConfiguration('camera_transport').perform(context).strip().lower()
    nodes = _optical_transforms(roles)
    if transport != 'shm':
        return nodes
    clock = {'use_sim_time': True}
    # The camera capture delivers bgra8 and its shared-memory stream is /<role>/color/shm/*.
    nodes.extend([
        ExecuteProcess(cmd=[
            sys.executable, os.path.join(share, 'scripts', 'sim_color_to_bgra.py'), '--ros-args',
            '-p', 'use_sim_time:=true',
            '-p', 'input_topics:=[' + ','.join(f'/{role}/color/image_raw' for role in roles) + ']',
            '-p', 'output_topics:=[' + ','.join(
                f'/{role}/color_bgra/image_raw' for role in roles) + ']',
        ], output='screen'),
        Node(
            package='rpp_camera_shm', executable='image_to_shm_bridge',
            name='sim_color_shm_bridge', output='screen',
            parameters=[{
                'input_topics': [f'/{role}/color_bgra/image_raw' for role in roles],
                **clock}],
            remappings=[(f'/{role}/color_bgra/shm/{part}', f'/{role}/color/shm/{part}')
                        for role in roles for part in ('region', 'frame')],
        ),
    ])
    # The simulator publishes depth in the color frame under /<role>/depth; the real
    # cameras publish it as aligned_depth_to_color.
    for role in roles:
        for stream in ('image_raw', 'camera_info'):
            nodes.append(Node(
                package='topic_tools', executable='relay', name=f'relay_{role}_depth_{stream}',
                arguments=[f'/{role}/depth/{stream}', f'/{role}/aligned_depth_to_color/{stream}'],
                parameters=[clock], output='screen',
            ))
    nodes.append(Node(
        package='rpp_camera_shm', executable='image_to_shm_bridge',
        name='sim_depth_shm_bridge', output='screen',
        parameters=[{
            'input_topics': [f'/{role}/aligned_depth_to_color/image_raw' for role in roles],
            **clock}],
    ))
    return nodes


def _robot_hw_interface(context):
    """Start the simulated hardware and render engine with a single active camera transport."""
    package = 'panda_umi_description'
    generic_launch = os.path.join(
        get_package_share_directory('generic_robot_description'), 'launch')
    transport = LaunchConfiguration('camera_transport').perform(context).strip().lower()
    compress_depth = LaunchConfiguration('compress_depth').perform(context).strip().lower() == 'true'
    depth_format = LaunchConfiguration('depth_format').perform(context).strip().lower()
    if transport == 'compressed':
        render_sink = 'native'
        color_plugin = 'compressed'
        depth_plugin = 'compressedDepth' if compress_depth else 'raw'
    elif transport == 'image':
        render_sink = 'native'
        color_plugin = 'raw'
        depth_plugin = 'raw'
    else:
        render_sink = 'native'
        color_plugin = 'raw'
        depth_plugin = 'raw'
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(generic_launch, 'robot_hw_interface.launch.py')),
        launch_arguments={
            'robot_config_pkg': package,
            'tf_prefix': LaunchConfiguration('tf_prefix'),
            'is_simulation': 'true',
            'show_gui': LaunchConfiguration('show_gui'),
            'debug_gui': LaunchConfiguration('debug_gui'),
            'sim_engine': LaunchConfiguration('sim_engine'),
            'sim_config': LaunchConfiguration('scene'),
            'render_image_transport': render_sink,
            'render_color_transport': color_plugin,
            'render_depth_transport': depth_plugin,
            'render_depth_format': depth_format,
            'sim_driver_start_robot_state_publisher': 'false',
            'start_robot_state_publisher': 'false',
            'start_sim_colliders': 'false',
        }.items(),
    )]


def generate_launch_description():
    package = 'panda_umi_description'
    share = get_package_share_directory(package)
    scene = os.path.join(share, 'config', 'pick_and_sort_scene.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('scene', default_value=scene,
                              description='Simulation scene file'),
        DeclareLaunchArgument('show_gui', default_value='false',
                              description='Open the render-engine viewer window'),
        DeclareLaunchArgument('debug_gui', default_value='false',
                              description="Open the physics engine's debug window"),
        DeclareLaunchArgument('tf_prefix', default_value='panda_umi_'),
        DeclareLaunchArgument('sim_engine', default_value='',
                              description='Physics engine; empty selects the default'),
        DeclareLaunchArgument('control_start_delay', default_value='0.0',
                              description='Deprecated; simulated control runs in '
                                          'sim_control.launch.py'),
        DeclareLaunchArgument('cameras', default_value=DEFAULT_CAMERAS,
                              description='Comma separated pole camera roles'),
        DeclareLaunchArgument('camera_transport', default_value='shm',
                              choices=['shm', 'image', 'compressed'],
                              description='Single camera transport for the pipeline: shm '
                                          '(single-host SHM), image (raw ROS Image), or '
                                          'compressed (JPEG color, raw or RVL depth)'),
        DeclareLaunchArgument('compress_depth', default_value='false',
                              choices=['true', 'false'],
                              description='Compress depth via RVL compressedDepth when '
                                          'camera_transport is compressed (off by default)'),
        DeclareLaunchArgument('depth_format', default_value='rvl',
                              choices=['rvl', 'png'],
                              description='Codec for compressedDepth when compress_depth is true'),
        # Spinning BLAS workers in the simulator and renderer starve the physics loop.
        SetEnvironmentVariable('OMP_NUM_THREADS', os.environ.get('OMP_NUM_THREADS', '1')),
        SetEnvironmentVariable('OPENBLAS_NUM_THREADS', os.environ.get('OPENBLAS_NUM_THREADS', '1')),
        SetEnvironmentVariable('MKL_NUM_THREADS', os.environ.get('MKL_NUM_THREADS', '1')),
        OpaqueFunction(function=_robot_hw_interface),
        OpaqueFunction(function=_camera_streams),
    ])
