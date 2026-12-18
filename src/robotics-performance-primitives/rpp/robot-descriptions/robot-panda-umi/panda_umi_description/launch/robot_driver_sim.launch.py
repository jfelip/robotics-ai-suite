import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile


def _controller_spawner(robot_ns, controller):
    return Node(
        package='controller_manager',
        executable='spawner',
        namespace=robot_ns,
        arguments=[controller, '--controller-manager', 'controller_manager'],
        output='screen',
    )


def launch_setup(ctx):
    robot_ns = LaunchConfiguration('robot_ns').perform(ctx)
    tf_prefix = LaunchConfiguration('tf_prefix').perform(ctx)
    sim_prefix = LaunchConfiguration('sim_prefix').perform(ctx)
    start_control_manager = LaunchConfiguration('start_control_manager').perform(ctx).lower() in (
        'true', '1', 'yes', 'on'
    )
    start_controllers = LaunchConfiguration('start_controllers').perform(ctx).lower() in (
        'true', '1', 'yes', 'on'
    )
    start_robot_state_publisher = LaunchConfiguration(
        'start_robot_state_publisher'
    ).perform(ctx).lower() in ('true', '1', 'yes', 'on')
    robot_description_file = LaunchConfiguration('robot_description_file').perform(ctx)
    package_share = get_package_share_directory('panda_umi_description')

    robot_description = xacro.process_file(
        robot_description_file,
        mappings={
            'robot_name': robot_ns,
            'prefix': tf_prefix,
            'sim_prefix': sim_prefix,
            'is_simulation': 'true',
            'use_upstream_franka': 'false',
            'ros2_control_real': 'false',
            'generate_ros2_control_tag': 'true',
            'use_fake_hardware': 'false',
            'fake_sensor_commands': 'false',
        },
    ).toprettyxml(indent='  ')

    controller_parameters = [
        ParameterFile(
            os.path.join(package_share, 'config', 'controller_manager.yaml'),
            allow_substs=True,
        ),
        ParameterFile(
            os.path.join(package_share, 'config', 'arm_controllers.yaml'),
            allow_substs=True,
        ),
        ParameterFile(
            os.path.join(package_share, 'config', 'gripper_controllers.yaml'),
            allow_substs=True,
        ),
        ParameterFile(
            os.path.join(package_share, 'config', 'sim_sensor_broadcaster.yaml'),
            allow_substs=True,
        ),
    ]

    nodes = []
    if start_robot_state_publisher:
        nodes.append(Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace=robot_ns,
            parameters=[{
                'robot_description': robot_description,
                'publish_frequency': 250.0,
                'use_sim_time': True,
            }],
            output='screen',
        ))
    if start_control_manager:
        nodes.append(Node(
            package='controller_manager',
            executable='ros2_control_node',
            namespace=robot_ns,
            parameters=controller_parameters + [
                {'robot_description': robot_description},
                {'use_sim_time': True},
            ],
            output='screen',
        ))
        if start_controllers:
            nodes.extend([
                TimerAction(
                    period=5.0,
                    actions=[
                        _controller_spawner(robot_ns, 'joint_state_broadcaster'),
                        _controller_spawner(robot_ns, 'fr3_ft_sensor_broadcaster'),
                        _controller_spawner(robot_ns, 'arm_forward_velocity_controller'),
                        _controller_spawner(robot_ns, 'gripper_forward_position_controller'),
                    ],
                ),
            ])
    return nodes


def generate_launch_description():
    namespace_arg = DeclareLaunchArgument(
        'robot_ns', description='Robot namespace')
    tf_prefix_arg = DeclareLaunchArgument(
        'tf_prefix', description='TF prefix for the robot')
    sim_prefix_arg = DeclareLaunchArgument(
        'sim_prefix', default_value='physics_sim',
        description='Namespace for simulator transport topics')
    start_control_manager_arg = DeclareLaunchArgument(
        'start_control_manager', default_value='false',
        description=(
            'Start ros2_control_node in this launch; normally false because '
            'generic_robot_description owns the control process'))
    start_controllers_arg = DeclareLaunchArgument(
        'start_controllers', default_value='false',
        description=(
            'Spawn simulated controllers in this launch; normally false because '
            'generic_robot_description owns controller startup'))
    start_robot_state_publisher_arg = DeclareLaunchArgument(
        'start_robot_state_publisher', default_value='true',
        description='Start robot_state_publisher in this launch')
    xacro_file_arg = DeclareLaunchArgument(
        'robot_description_file', description='Path to the robot xacro file')

    return LaunchDescription([
        namespace_arg,
        tf_prefix_arg,
        sim_prefix_arg,
        start_control_manager_arg,
        start_controllers_arg,
        start_robot_state_publisher_arg,
        xacro_file_arg,
        OpaqueFunction(function=launch_setup),
    ])
