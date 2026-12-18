# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""
Visualizer Launch File

Launches the physics simulation visualizer node.

Supports two usage patterns:

1. Uniform interface (recommended, matches other stack launch files):
   ros2 launch physics_sim_view visualizer.launch.py \
       robot_config_pkg:=panda_umi_description \
       tf_prefix:=panda_umi_ \
       is_simulation:=true

2. Direct config file (for custom configurations):
   ros2 launch physics_sim_view visualizer.launch.py \
       sim_config_file:=/path/to/config.yaml

When using robot_config_pkg, the sim_config_file is automatically derived from:
    <robot_config_pkg>/config/default_sim_scene.yaml
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory


def launch_setup(ctx):
    pkg_share = get_package_share_directory('physics_sim_view')
    default_config_file = os.path.join(pkg_share, 'config', 'visualizer_config.yaml')
    
    # Get launch arguments
    robot_config_pkg = LaunchConfiguration('robot_config_pkg').perform(ctx)
    is_simulation = LaunchConfiguration('is_simulation').perform(ctx).lower() == 'true'
    sim_config_file = LaunchConfiguration('sim_config_file').perform(ctx)
    config_file = LaunchConfiguration('config_file').perform(ctx)
    use_sim_time = LaunchConfiguration('use_sim_time').perform(ctx)
    
    # If use_sim_time not explicitly set, derive from is_simulation
    if use_sim_time == '':
        use_sim_time = 'true' if is_simulation else 'false'
    
    # Derive sim_config_file from robot_config_pkg if not provided directly
    if not sim_config_file and robot_config_pkg:
        try:
            robot_pkg_share = get_package_share_directory(robot_config_pkg)
            sim_config_file = os.path.join(robot_pkg_share, 'config', 'default_sim_scene.yaml')
            if not os.path.exists(sim_config_file):
                print(f"WARNING: Derived sim_config_file does not exist: {sim_config_file}")
                sim_config_file = ''
        except Exception as e:
            print(f"WARNING: Could not find robot_config_pkg '{robot_config_pkg}': {e}")
    
    # Use default config file if not provided
    if not config_file:
        config_file = default_config_file

    visualizer_node = Node(
        package='physics_sim_view',
        executable='visualizer',
        name='visualizer_node',
        parameters=[
            config_file,
            {
                'use_sim_time': use_sim_time.lower() == 'true',
                'config_file': sim_config_file,
            }
        ],
        output='screen'
    )

    return [visualizer_node]


def generate_launch_description():
    pkg_share = get_package_share_directory('physics_sim_view')
    default_config_file = os.path.join(pkg_share, 'config', 'visualizer_config.yaml')

    # Uniform interface arguments (matches robot_hw_interface and robot_control)
    robot_config_pkg_arg = DeclareLaunchArgument(
        'robot_config_pkg',
        default_value='',
        description='Package containing robot configuration files (uniform interface)'
    )

    tf_prefix_arg = DeclareLaunchArgument(
        'tf_prefix',
        default_value='',
        description='Robot TF prefix (uniform interface, reserved for future use)'
    )

    is_simulation_arg = DeclareLaunchArgument(
        'is_simulation',
        default_value='true',
        description='True for simulation mode (uniform interface)'
    )

    # Direct config arguments (for custom configurations)
    config_file_arg = DeclareLaunchArgument(
        'config_file',
        default_value=default_config_file,
        description='Path to visualizer configuration file'
    )

    sim_config_file_arg = DeclareLaunchArgument(
        'sim_config_file',
        default_value='',
        description='Path to simulation config YAML (overrides robot_config_pkg derivation)'
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='',
        description='Use simulation time (defaults to is_simulation value if not set)'
    )

    return LaunchDescription([
        robot_config_pkg_arg,
        tf_prefix_arg,
        is_simulation_arg,
        config_file_arg,
        sim_config_file_arg,
        use_sim_time_arg,
        OpaqueFunction(function=launch_setup)
    ])
