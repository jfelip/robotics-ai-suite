# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Start the intel_peg differential IK node.

The node reads an optional parameters file first, then the launch arguments
below. An empty launch argument leaves the parameter to the file or to the node
default. robot_urdf and ee_frame are required, here or in the parameters file.

Example:
    ros2 launch policy_execution_guardrails intel_peg.launch.py \\
        robot_urdf:=/path/to/robot.urdf base_frame:=base_link ee_frame:=tool0 \\
        params_file:=/path/to/intel_peg.yaml
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PACKAGE = 'policy_execution_guardrails'

# Node parameters that can be set from the command line, with their descriptions.
PARAMETER_ARGUMENTS = {
    'robot_urdf': 'URDF file of the robot',
    'base_frame': 'Base frame of the kinematic chain',
    'ee_frame': 'End-effector frame of the kinematic chain',
    'method': ('Solver flavor: intel_peg (= intel_peg_dense_cached_rr), '
               'intel_peg_dense_cached or intel_peg_dense'),
    'cpu_affinity': 'CPU list of the control-loop thread, for example 15',
    'background_cpu_affinity': 'CPU list of the other threads, for example 4-11',
}


def _value(context, name: str) -> str:
    return LaunchConfiguration(name).perform(context).strip()


def _launch_setup(context):
    name = _value(context, 'name')
    namespace = _value(context, 'namespace').strip('/')
    params_file = _value(context, 'params_file')
    overrides = {key: _value(context, key) for key in PARAMETER_ARGUMENTS}
    overrides = {key: value for key, value in overrides.items() if value}
    overrides['use_sim_time'] = _value(context, 'use_sim_time').lower() == 'true'

    actions = [Node(
        package=PACKAGE,
        executable='intel_peg_node',
        name=name,
        namespace=namespace,
        output='screen',
        parameters=([params_file] if params_file else []) + [overrides],
    )]

    constraints_file = _value(context, 'collision_constraints_file')
    if constraints_file:
        node_path = f'/{namespace}/{name}' if namespace else f'/{name}'
        actions.append(Node(
            package=PACKAGE,
            executable='collision_constraint_loader_node.py',
            name=f'{name}_collision_loader',
            namespace=namespace,
            output='screen',
            parameters=[{
                'constraints_file': constraints_file,
                'target_services': [f'{node_path}/add_collision'],
                'use_sim_time': overrides['use_sim_time'],
            }],
        ))
    return actions


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument('name', default_value='intel_peg', description='Node name'),
        DeclareLaunchArgument('namespace', default_value='', description='Node namespace'),
        DeclareLaunchArgument('params_file', default_value='',
                              description='YAML parameters file, applied first'),
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='Use the /clock topic'),
        DeclareLaunchArgument('collision_constraints_file', default_value='',
                              description='YAML file of static obstacles to load at start'),
    ]
    arguments += [
        DeclareLaunchArgument(key, default_value='', description=description)
        for key, description in PARAMETER_ARGUMENTS.items()
    ]
    return LaunchDescription(arguments + [OpaqueFunction(function=_launch_setup)])
