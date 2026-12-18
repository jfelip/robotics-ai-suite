# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Launch the action chunk executor from a parameter file with generic overrides."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# Robot-independent parameters that can be overridden on the command line.
# Robot-specific topics, frames and controllers belong in params_file.
_OVERRIDES = (
    ("action_topic", "/action_chunk", "Timestamped action-chunk input topic"),
    (
        "action_mode",
        "cartesian_delta_pose",
        "cartesian_delta_pose, task_space_twist, or joint_velocity",
    ),
    ("action_dimension", "0", "Action dimension; 0 selects the mode default"),
    ("publish_gripper_commands", "true", "Publish gripper values from action chunks"),
)


def generate_launch_description() -> LaunchDescription:
    """Create the package launch description."""
    default_params = PathJoinSubstitution(
        [FindPackageShare("action_chunk_executor"), "config", "action_chunk_executor.yaml"]
    )
    arguments = [
        DeclareLaunchArgument(
            "params_file",
            default_value=default_params,
            description="YAML parameter file for action_chunk_executor",
        ),
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Use the ROS simulation clock",
        ),
    ]
    arguments += [
        DeclareLaunchArgument(name, default_value=default, description=description)
        for name, default, description in _OVERRIDES
    ]
    overrides = {name: LaunchConfiguration(name) for name, _, _ in _OVERRIDES}
    overrides["use_sim_time"] = LaunchConfiguration("use_sim_time")
    return LaunchDescription(
        arguments
        + [
            Node(
                package="action_chunk_executor",
                executable="action_chunk_executor_node",
                name="action_chunk_executor",
                output="screen",
                parameters=[LaunchConfiguration("params_file"), overrides],
            ),
        ]
    )
