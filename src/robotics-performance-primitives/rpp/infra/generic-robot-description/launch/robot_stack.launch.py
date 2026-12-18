# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Starts the complete robot stack.

The stack includes the two launch files that it is made of:
- robot_hw_interface.launch.py: Hardware/simulation interface and robot state publisher.
- robot_control.launch.py: Controller manager, controllers, IK, and optional planning.

The split launch files own the generic robot description contract resolution.
This file only forwards launch arguments so the stack path stays identical to
running the hardware and control launches separately.
"""

import os

from ament_index_python.packages import get_package_share_directory as FindPackageShare
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def launch_setup(ctx):
    """Includes the interface and control launch files with the stack arguments.

    Args:
        ctx: The launch context used to read the launch arguments.

    Returns:
        The include actions of the interface and of the control.
    """
    nodes_to_start = []

    robot_config_pkg = LaunchConfiguration('robot_config_pkg').perform(ctx)
    robot_config_file = LaunchConfiguration('robot_config_file').perform(ctx)
    tf_prefix = LaunchConfiguration('tf_prefix').perform(ctx)
    is_simulation = LaunchConfiguration('is_simulation').perform(ctx)
    show_gui = LaunchConfiguration('show_gui').perform(ctx)
    debug_gui = LaunchConfiguration('debug_gui').perform(ctx)
    use_fake_hardware = LaunchConfiguration('use_fake_hardware').perform(ctx)
    start_control_controllers = LaunchConfiguration('start_control_controllers').perform(ctx)
    force_regenerate = LaunchConfiguration('force_regenerate').perform(ctx)
    sim_config = LaunchConfiguration('sim_config').perform(ctx)
    sim_prefix = LaunchConfiguration('sim_prefix').perform(ctx)

    common_args = {
        'robot_config_pkg': robot_config_pkg,
        'robot_config_file': robot_config_file,
        'tf_prefix': tf_prefix,
        'is_simulation': is_simulation,
        'sim_prefix': sim_prefix,
    }

    print("\n=== Robot Stack ===")
    print(f"--| Config package: {robot_config_pkg}")
    print(f"--| Config file: {robot_config_file}")
    if tf_prefix:
        print(f"--| TF prefix override: {tf_prefix}")
    if is_simulation:
        print(f"--| Simulation override: {is_simulation}")

    interface_args = dict(common_args)
    interface_args.update({
        'show_gui': show_gui,
        'debug_gui': debug_gui,
        'use_fake_hardware': use_fake_hardware,
        'start_control_controllers': 'false',
        'sim_start_control_manager': 'false',
        'sim_start_controllers': 'false',
        'force_regenerate': force_regenerate,
        'sim_config': sim_config,
    })

    generic_share = FindPackageShare('generic_robot_description')
    interface_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(generic_share, 'launch', 'robot_hw_interface.launch.py')),
        launch_arguments=interface_args.items(),
    )
    nodes_to_start.append(interface_include)

    control_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(generic_share, 'launch', 'robot_control.launch.py')),
        launch_arguments={
            **common_args,
            'start_control_controllers': start_control_controllers,
        }.items(),
    )
    nodes_to_start.append(control_include)

    print("=== Robot Stack setup complete ===\n")
    return nodes_to_start


def generate_launch_description():
    """Declare the stack arguments and the setup function of this launch file."""
    config_pkg = DeclareLaunchArgument(
        'robot_config_pkg',
        description='Package containing robot configuration files',
    )
    config_file = DeclareLaunchArgument(
        'robot_config_file',
        default_value='default_params.yaml',
        description='Configuration file name (in config/ directory)',
    )
    tf_prefix = DeclareLaunchArgument(
        'tf_prefix',
        default_value='',
        description='TF prefix override for the robot instance',
    )
    is_simulation = DeclareLaunchArgument(
        'is_simulation',
        default_value='',
        description='True for simulation, False for real robot; defaults to robot config',
    )
    show_gui = DeclareLaunchArgument(
        'show_gui',
        default_value='',
        description='Open the simulation viewer window; defaults to robot config',
    )
    debug_gui = DeclareLaunchArgument(
        'debug_gui',
        default_value='',
        description="Open the physics engine's debug window; defaults to false",
    )
    use_fake_hardware = DeclareLaunchArgument(
        'use_fake_hardware',
        default_value='',
        description='Use fake hardware when launching the real robot driver path',
    )
    start_control_controllers = DeclareLaunchArgument(
        'start_control_controllers',
        default_value='true',
        description='Let generic control launch spawn the robot command controllers',
    )
    force_regenerate = DeclareLaunchArgument(
        'force_regenerate',
        default_value='false',
        description='Force regeneration of the simulation URDF files',
    )
    sim_config = DeclareLaunchArgument(
        'sim_config',
        default_value='',
        description='Override the simulation scene config from the robot config file',
    )
    sim_prefix_arg = DeclareLaunchArgument(
        'sim_prefix',
        default_value='',
        description=('Simulation transport prefix; overrides SIMULATION.prefix, '
                     'which overrides physics_sim'),
    )

    opfunc = OpaqueFunction(function=launch_setup)

    env_actions = []
    ros_discovery_server = os.environ.get('ROS_DISCOVERY_SERVER', '')
    if ros_discovery_server:
        env_actions.append(SetEnvironmentVariable('ROS_DISCOVERY_SERVER', ros_discovery_server))
        print(f"[DDS] Using Discovery Server: {ros_discovery_server}")
    fastrtps_profiles = os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE', '')
    if fastrtps_profiles:
        env_actions.append(
            SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', fastrtps_profiles))

    ld = LaunchDescription(env_actions + [
        config_pkg,
        config_file,
        tf_prefix,
        is_simulation,
        show_gui,
        debug_gui,
        use_fake_hardware,
        start_control_controllers,
        force_regenerate,
        sim_config,
        sim_prefix_arg,
    ])
    ld.add_action(opfunc)
    return ld
