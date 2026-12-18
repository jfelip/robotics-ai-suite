# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Simulated Panda UMI ros2_control stack (robot-hardware service in simulation).

Waits for the physics simulator's /clock and arm joint-state transport topics to
come online (locally or from a remote simulation host), then starts:

* ``robot_state_publisher`` publishing ``/tf``, ``/tf_static``, and
  ``/panda_umi/robot_description`` from ``/panda_umi/joint_states``;
* ``generic_robot_description/launch/robot_control.launch.py`` in simulation
  mode (``ros2_control_node`` with ``physics_sim/TopicBasedHardwareInterface``,
  ``joint_state_broadcaster``, and the arm/gripper controllers; IK stays in
  ``constraint-control``);
* ``sim_gripper_bridge.py`` bridging ``/panda_umi/franka_gripper/*`` onto the
  simulated gripper forward-position controller.
"""

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    Shutdown,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

DEFAULT_ROBOT_NS = 'panda_umi'
DEFAULT_TF_PREFIX = 'panda_umi_'
DEFAULT_SIM_PREFIX = 'physics_sim'
DEFAULT_WAIT_TIMEOUT_S = '300.0'
DEFAULT_GRIPPER_BRIDGE_DELAY_S = '15.0'
DEFAULT_ROBOT_STATE_PUB_FREQ = 250.0


def _robot_description(share: str, robot_ns: str, tf_prefix: str, sim_prefix: str) -> Command:
    """Build the xacro command for simulated robot_state_publisher."""
    xacro_path = os.path.join(share, 'urdf', 'panda_umi.urdf.xacro')
    return Command([
        'xacro ',
        xacro_path,
        f' robot_name:={robot_ns}',
        f' prefix:={tf_prefix}',
        f' sim_prefix:={sim_prefix}',
        ' is_simulation:=true',
        ' use_upstream_franka:=false',
        ' ros2_control_real:=false',
        ' generate_ros2_control_tag:=true',
        ' use_fake_hardware:=false',
        ' fake_sensor_commands:=false',
    ])


def _control_stack_actions(context) -> list:
    """Build the simulated robot_state_publisher, ros2_control, and gripper bridge."""
    package = 'panda_umi_description'
    share = get_package_share_directory(package)
    generic_launch = os.path.join(
        get_package_share_directory('generic_robot_description'), 'launch')

    robot_ns = LaunchConfiguration('robot_ns').perform(context)
    tf_prefix = LaunchConfiguration('tf_prefix').perform(context)
    sim_prefix = LaunchConfiguration('sim_prefix').perform(context)
    cpu_affinity = LaunchConfiguration('ros2_control_cpu_affinity').perform(context)
    gripper_delay = float(LaunchConfiguration('gripper_bridge_delay').perform(context))

    robot_description = _robot_description(share, robot_ns, tf_prefix, sim_prefix)

    state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace=robot_ns,
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': ParameterValue(robot_description, value_type=str),
            'publish_frequency': DEFAULT_ROBOT_STATE_PUB_FREQ,
            'use_sim_time': True,
        }],
    )

    robot_control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(generic_launch, 'robot_control.launch.py')),
        launch_arguments={
            'robot_config_pkg': package,
            'tf_prefix': tf_prefix,
            'sim_prefix': sim_prefix,
            'is_simulation': 'true',
            'start_ik': 'false',
            'start_moveit': 'false',
            'ros2_control_cpu_affinity': cpu_affinity,
        }.items(),
    )

    # Start the gripper bridge after the controllers have activated: running it
    # during the controller manager's initial switch causes that switch to time out.
    gripper_bridge = TimerAction(
        period=gripper_delay,
        actions=[ExecuteProcess(cmd=[
            sys.executable,
            os.path.join(share, 'scripts', 'sim_gripper_bridge.py'),
            '--ros-args', '-p', 'use_sim_time:=true',
        ], output='screen')],
    )

    return [state_publisher, robot_control, gripper_bridge]


def _setup(context) -> list:
    share = get_package_share_directory('panda_umi_description')
    robot_ns = LaunchConfiguration('robot_ns').perform(context)
    sim_prefix = LaunchConfiguration('sim_prefix').perform(context)
    wait_timeout = LaunchConfiguration('wait_for_sim_timeout').perform(context)

    wait_proc = ExecuteProcess(
        cmd=[
            sys.executable,
            os.path.join(share, 'scripts', 'wait_for_sim_ready.py'),
            '--sim-prefix', sim_prefix,
            '--robot-name', robot_ns,
            '--timeout', wait_timeout,
        ],
        output='screen',
    )

    def _on_wait_exit(event, _ctx):
        if event.returncode != 0:
            return [Shutdown(
                reason=f'Simulator readiness wait failed (exit code {event.returncode})')]
        return _control_stack_actions(context)

    return [
        wait_proc,
        RegisterEventHandler(OnProcessExit(target_action=wait_proc, on_exit=_on_wait_exit)),
    ]


def generate_launch_description() -> LaunchDescription:
    """Declare arguments and wire simulator-gated simulated control bringup."""
    return LaunchDescription([
        DeclareLaunchArgument('robot_ns', default_value=DEFAULT_ROBOT_NS,
                              description='Robot namespace'),
        DeclareLaunchArgument('tf_prefix', default_value=DEFAULT_TF_PREFIX,
                              description='TF prefix for robot links and joints'),
        DeclareLaunchArgument('sim_prefix', default_value=DEFAULT_SIM_PREFIX,
                              description='Simulator topic namespace prefix'),
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='Use simulated /clock time (always true in simulation)'),
        DeclareLaunchArgument('ros2_control_cpu_affinity', default_value='',
                              description='Optional taskset CPU list for ros2_control_node'),
        DeclareLaunchArgument('wait_for_sim_timeout', default_value=DEFAULT_WAIT_TIMEOUT_S,
                              description='Seconds to wait for /clock and simulator joint states'),
        DeclareLaunchArgument('gripper_bridge_delay', default_value=DEFAULT_GRIPPER_BRIDGE_DELAY_S,
                              description='Seconds after control start to launch gripper bridge'),
        SetEnvironmentVariable('OMP_NUM_THREADS', os.environ.get('OMP_NUM_THREADS', '1')),
        SetEnvironmentVariable('OPENBLAS_NUM_THREADS', os.environ.get('OPENBLAS_NUM_THREADS', '1')),
        SetEnvironmentVariable('MKL_NUM_THREADS', os.environ.get('MKL_NUM_THREADS', '1')),
        OpaqueFunction(function=_setup),
    ])
