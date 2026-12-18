# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""ROS parameters of the action chunk executor: defaults, declaration and validation."""

from __future__ import annotations

from dataclasses import dataclass, fields

from rclpy.node import Node

ACTION_MODES = ("cartesian_delta_pose", "task_space_twist", "joint_velocity")


@dataclass(frozen=True)
class ExecutorParameters:
    """Static node configuration. Field defaults are the declared ROS defaults.

    Defaults are robot neutral: command outputs are private to the node
    (``~/...``), joint states are read from the relative ``joint_states`` topic
    and frames are empty, so each robot configures them in its parameter file
    (``config/action_chunk_executor.yaml`` is the Panda reference).
    """

    # Policy input and command outputs.
    action_topic: str = "/action_chunk"
    action_mode: str = "cartesian_delta_pose"
    action_dimension: int = 0
    action_qos_reliability: str = "best_effort"
    twist_topic: str = "/twist_controller/reference"
    joint_velocity_input_topic: str = "~/joint_velocity_cmd"
    gripper_command_topic: str = "~/gripper_cmd"
    gripper_command_message_type: str = "float64"
    marker_topic: str = "/action_trajectory"

    # Frames and robot model used for twists and RViz markers.
    base_frame: str = ""
    end_effector_frame: str = ""
    joint_state_topic: str = "joint_states"
    robot_urdf: str = ""
    robot_model_ee_frame: str = ""
    debug: bool = True

    # Execution timing.
    trajectory_rate_hz: float = 15.0
    execution_timestamp_mode: str = "observation"
    visualization_rate_hz: float = 30.0
    blend_time_s: float = 0.0
    max_future_timestamp_s: float = 0.05
    input_timeout_s: float = 0.0
    zero_hold_time_s: float = 0.02
    publish_zero_on_completion: bool = False
    release_controllers_on_completion: bool = False
    max_linear_speed_mps: float = 0.0
    max_angular_speed_rad_s: float = 0.0

    # Gripper output.
    publish_gripper_commands: bool = True
    gripper_command_mode: str = "effort"
    gripper_closed_position: float = 0.0
    gripper_open_position: float = 0.08
    gripper_effort_n: float = 10.0
    gripper_quantization_m: float = 0.01

    # ros2_control lifecycle and the executor's own services.
    manage_controllers: bool = True
    prepare_on_start: bool = True
    motion_controllers: tuple[str, ...] = ("twist_controller",)
    # ROS cannot infer the type of an empty array; [""] declares a string array.
    conflicting_controllers: tuple[str, ...] = ("",)
    controller_manager_name: str = "/controller_manager"
    controller_switch_timeout_s: float = 1.0
    controller_state_refresh_s: float = 1.0
    diff_ik_enable_service: str = ""
    diff_ik_feedback_topic: str = ""
    velocity_shaping_enable_service: str = ""
    velocity_shaping_feedback_topic: str = ""
    recovery_service: str = ""
    recovery_settle_s: float = 1.0
    recovery_timeout_s: float = 30.0
    prepare_service: str = "/action_chunk_executor/prepare"
    stop_service: str = "/action_chunk_executor/stop"
    ready_topic: str = "/action_chunk_executor/ready"

    @classmethod
    def declare(cls, node: Node) -> ExecutorParameters:
        """Declare every parameter on ``node`` and return the validated values."""
        for field in fields(cls):
            default = field.default
            node.declare_parameter(
                field.name, list(default) if isinstance(default, tuple) else default
            )
        values = {
            field.name: _coerce(node.get_parameter(field.name).value, field.default)
            for field in fields(cls)
        }
        parameters = cls(**values)
        parameters.validate()
        return parameters

    def validate(self) -> None:
        """Fail fast on invalid static configuration."""
        self._validate_ranges()
        self._validate_choices()
        self._validate_frames()
        self._validate_gripper()

    def _validate_ranges(self) -> None:
        positive = (
            "trajectory_rate_hz",
            "controller_switch_timeout_s",
            "controller_state_refresh_s",
            "recovery_timeout_s",
        )
        for name in positive:
            if getattr(self, name) <= 0.0:
                raise ValueError(f"parameter '{name}' must be > 0")
        non_negative = (
            "visualization_rate_hz",
            "blend_time_s",
            "max_future_timestamp_s",
            "input_timeout_s",
            "zero_hold_time_s",
            "max_linear_speed_mps",
            "max_angular_speed_rad_s",
        )
        for name in non_negative:
            if getattr(self, name) < 0.0:
                raise ValueError(f"parameter '{name}' must be >= 0")

    def _validate_choices(self) -> None:
        if self.action_qos_reliability.lower() not in {"best_effort", "reliable"}:
            raise ValueError("action_qos_reliability must be 'best_effort' or 'reliable'")
        if self.action_mode not in ACTION_MODES:
            raise ValueError(
                "action_mode must be 'cartesian_delta_pose', 'task_space_twist', "
                "or 'joint_velocity'"
            )
        if self.action_dimension < 0:
            raise ValueError("action_dimension must be >= 0")

    def _validate_frames(self) -> None:
        """Require the frames that the configured outputs actually use."""
        publishes_twist = self.action_mode != "joint_velocity"
        visualizes = self.visualization_rate_hz > 0.0
        if (publishes_twist or visualizes) and not self.base_frame.strip():
            raise ValueError(
                "parameter 'base_frame' cannot be empty: set the robot base frame "
                "used for Twist commands and RViz markers"
            )
        if visualizes and not self.end_effector_frame.strip():
            raise ValueError(
                "parameter 'end_effector_frame' cannot be empty while "
                "visualization_rate_hz > 0: set the TF frame that anchors the "
                "RViz markers, or set visualization_rate_hz to 0"
            )

    def _validate_gripper(self) -> None:
        if self.gripper_open_position < self.gripper_closed_position:
            raise ValueError("gripper_open_position must be >= gripper_closed_position")
        if self.gripper_quantization_m <= 0.0:
            raise ValueError("gripper_quantization_m must be > 0")
        if self.gripper_command_mode not in ("position", "effort"):
            raise ValueError("gripper_command_mode must be 'position' or 'effort'")
        if self.gripper_effort_n <= 0.0:
            raise ValueError("gripper_effort_n must be > 0")


def _coerce(value, default):
    """Convert a ROS parameter value to the Python type of its default."""
    if isinstance(default, tuple):
        return tuple(str(item) for item in value)
    return type(default)(value)
