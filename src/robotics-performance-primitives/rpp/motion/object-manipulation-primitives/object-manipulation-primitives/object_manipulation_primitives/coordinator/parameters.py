# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""ROS parameters of the manipulation coordinator: defaults, declaration and validation."""

from __future__ import annotations

from dataclasses import dataclass, fields
from math import isfinite, sqrt

from rclpy.exceptions import ParameterUninitializedException
from rclpy.node import Node
from rclpy.parameter import Parameter

from object_manipulation_primitives.catalog.models import Pose
from object_manipulation_primitives.execution.action_chunk_controller import (
    ActionChunkSettings,
    PdGains,
)
from object_manipulation_primitives.execution.interfaces import MotionTolerances

# Parameters the operator changes while the node runs (the RViz panel writes them).
REQUEST_PARAMETERS = {
    'requested_object_id': '',
    'requested_placement_area': '',
    'velocity_multiplier': 1.0,
    'display_grasp_count': 3,
    'robot_reach_xy_m': 0.75,
}

# Parameters the node writes to report its state (the RViz panel reads them).
# ROS cannot infer the type of an empty array; [''] declares a string array.
STATUS_PARAMETERS = {
    'operation_state': 'IDLE',
    'status_message': 'Ready',
    'selected_grasp_id': '',
    'catalog_object_ids': [''],
    'available_object_ids': [''],
    'placement_area_names': [''],
    'placement_area_colors': Parameter.Type.DOUBLE_ARRAY,
    'diff_ik_active': False,
    'velocity_shaping_active': False,
}


@dataclass(frozen=True)
class CoordinatorParameters:
    """Static coordinator configuration, read once at startup.

    Field defaults are the declared ROS defaults. They are robot neutral: the
    frames, the end-effector profile, the home pose and the robot topics are
    empty, and each robot sets them in its parameter file
    (``config/manipulation_coordinator.yaml`` is the Panda UMI reference). An
    empty optional topic or service disables that input. Outputs are private to
    the node (``~/...``).
    """

    # Catalog, scene and robot.
    catalog_path: str = ''
    placement_areas_config: str = ''
    end_effector_profile: str = ''
    base_frame: str = ''
    end_effector_frame: str = ''
    # Empty arrays declare an uninitialized double array: required, no default.
    home_pose_position: tuple[float, ...] = ()
    home_pose_orientation: tuple[float, ...] = ()

    # Inputs and outputs.
    semantic_tracks_topic: str = '/multiview_semantic_surflet_fusion/tracks'
    action_chunk_topic: str = '/action_chunk'
    action_chunk_ready_topic: str = '/action_chunk_executor/ready'
    action_chunk_prepare_service: str = '/action_chunk_executor/prepare'
    gripper_state_topic: str = ''
    diff_ik_state_topic: str = ''
    velocity_shaping_state_topic: str = ''
    ik_esdf_enable_service: str = ''
    external_wrench_topic: str = ''
    primitive_state_topic: str = '~/primitive_state'
    perceived_markers_topic: str = '~/perceived_objects/markers'
    end_effector_pose_topic: str = '~/end_effector_pose'
    motion_error_topic: str = '~/motion_error'
    zeroed_wrench_topic: str = '~/zeroed_wrench'

    # Operation timing and grasp display.
    tick_rate_hz: float = 15.0
    timeout_sec: float = 20.0
    detection_timeout_sec: float = 8.0
    grasp_settle_time_sec: float = 1.0
    display_grasp_translation_weight: float = 1.0
    display_grasp_rotation_weight: float = 0.25

    # Action-chunk motion.
    action_chunk_length: int = 15
    action_chunk_rate_hz: float = 15.0
    action_chunk_motion_profile: str = 's_profile'
    action_chunk_max_linear_speed_mps: float = 0.3
    action_chunk_max_angular_speed_rps: float = 0.5
    action_chunk_gripper_settle_time_sec: float = 0.5
    action_chunk_gripper_quantization_m: float = 0.01
    action_chunk_stop_ramp_time_sec: float = 0.1
    action_chunk_max_tf_age_sec: float = 0.1
    action_chunk_pd_linear_proportional_gain: float = 1.5
    action_chunk_pd_angular_proportional_gain: float = 1.0
    action_chunk_pd_linear_derivative_gain: float = 0.1
    action_chunk_pd_angular_derivative_gain: float = 0.01
    action_chunk_pd_linear_integral_gain: float = 0.03
    action_chunk_pd_angular_integral_gain: float = 0.006
    action_chunk_pd_derivative_filter_time_constant_sec: float = 0.03
    action_chunk_pd_integral_limit_linear_mps: float = 0.03
    action_chunk_pd_integral_limit_angular_rps: float = 0.03

    # Completion tolerances of each motion phase.
    arm_position_tolerance_m: float = 0.01
    arm_xy_position_tolerance_m: float = 0.003
    arm_rotation_tolerance_rad: float = 0.02
    pick_position_tolerance_m: float = 0.01
    pick_xy_position_tolerance_m: float = 0.002
    pick_rotation_tolerance_rad: float = 0.1
    lift_distance_m: float = 0.20
    lift_position_tolerance_m: float = 0.05
    lift_xy_position_tolerance_m: float = 0.05
    lift_rotation_tolerance_rad: float = 0.1
    place_position_tolerance_m: float = 0.02
    place_xy_position_tolerance_m: float = 0.02
    place_rotation_tolerance_rad: float = 0.1
    placement_transport_position_tolerance_m: float = 0.2
    placement_transport_xy_tolerance_m: float = 0.2
    placement_transport_rotation_tolerance_rad: float = 0.5

    # Force-torque placement.
    force_torque_enabled: bool = False
    force_torque_startup_tare_samples: int = 5
    force_feedback_timeout_sec: float = 0.2
    force_filter_time_constant_sec: float = 0.03
    placement_force_threshold_n: float = 9.0
    placement_approach_speed_scale: float = 0.2
    placement_release_dwell_time_sec: float = 0.5

    @classmethod
    def declare(cls, node: Node) -> CoordinatorParameters:
        """Declare every static parameter on ``node`` and return the validated values."""
        for field in fields(cls):
            default = field.default
            if default == ():
                node.declare_parameter(field.name, Parameter.Type.DOUBLE_ARRAY)
            else:
                node.declare_parameter(
                    field.name, list(default) if isinstance(default, tuple) else default)
        parameters = cls(**{
            field.name: _coerce(_value(node, field.name), field.default)
            for field in fields(cls)
        })
        parameters.validate()
        return parameters

    def validate(self) -> None:
        """Fail fast on invalid static configuration."""
        positive = (
            'tick_rate_hz', 'timeout_sec', 'detection_timeout_sec', 'action_chunk_length',
            'action_chunk_rate_hz', 'force_torque_startup_tare_samples',
        )
        for name in positive:
            if getattr(self, name) <= 0:
                raise ValueError(f"parameter '{name}' must be > 0")
        if not 0.0 < self.placement_approach_speed_scale <= 1.0:
            raise ValueError("parameter 'placement_approach_speed_scale' must be in (0, 1]")
        non_negative = (
            'grasp_settle_time_sec', 'lift_distance_m', 'placement_force_threshold_n',
            'placement_release_dwell_time_sec', 'display_grasp_translation_weight',
            'display_grasp_rotation_weight', 'force_feedback_timeout_sec',
            'force_filter_time_constant_sec',
        )
        for name in non_negative:
            if getattr(self, name) < 0.0:
                raise ValueError(f"parameter '{name}' must be >= 0")

    def missing_robot_configuration(self) -> list[str]:
        """Return the robot parameters that must be set before commanding motion."""
        missing = [
            name for name in ('base_frame', 'end_effector_frame', 'end_effector_profile')
            if not getattr(self, name).strip()
        ]
        if len(self.home_pose_position) != 3 or not all(map(isfinite, self.home_pose_position)):
            missing.append('home_pose_position')
        orientation = self.home_pose_orientation
        if len(orientation) != 4 or not sqrt(sum(value * value for value in orientation)) > 0.0:
            missing.append('home_pose_orientation')
        if self.force_torque_enabled and not self.external_wrench_topic:
            missing.append('external_wrench_topic')
        return missing

    def home_pose(self) -> Pose:
        """Return the home pose of the end effector with a normalized orientation."""
        norm = sqrt(sum(value * value for value in self.home_pose_orientation))
        return Pose(
            position=self.home_pose_position,
            orientation_xyzw=tuple(value / norm for value in self.home_pose_orientation))

    def action_chunk_settings(self, min_width_m: float, max_width_m: float) -> ActionChunkSettings:
        """Return the controller settings for a gripper with the given width range."""
        return ActionChunkSettings(
            base_frame=self.base_frame,
            end_effector_frame=self.end_effector_frame,
            action_topic=self.action_chunk_topic,
            ready_topic=self.action_chunk_ready_topic,
            prepare_service=self.action_chunk_prepare_service,
            gripper_state_topic=self.gripper_state_topic,
            chunk_length=self.action_chunk_length,
            chunk_rate_hz=self.action_chunk_rate_hz,
            motion_profile=self.action_chunk_motion_profile,
            max_linear_speed_mps=self.action_chunk_max_linear_speed_mps,
            max_angular_speed_rps=self.action_chunk_max_angular_speed_rps,
            tolerances=self.tolerances('arm'),
            gripper_min_width_m=min_width_m,
            gripper_max_width_m=max_width_m,
            gripper_settle_time_sec=self.action_chunk_gripper_settle_time_sec,
            gripper_quantization_m=self.action_chunk_gripper_quantization_m,
            stop_ramp_time_sec=self.action_chunk_stop_ramp_time_sec,
            max_tf_age_sec=self.action_chunk_max_tf_age_sec,
            pd=PdGains(
                linear_proportional=self.action_chunk_pd_linear_proportional_gain,
                angular_proportional=self.action_chunk_pd_angular_proportional_gain,
                linear_derivative=self.action_chunk_pd_linear_derivative_gain,
                angular_derivative=self.action_chunk_pd_angular_derivative_gain,
                linear_integral=self.action_chunk_pd_linear_integral_gain,
                angular_integral=self.action_chunk_pd_angular_integral_gain,
                derivative_filter_time_constant_sec=(
                    self.action_chunk_pd_derivative_filter_time_constant_sec),
                integral_limit_linear_mps=self.action_chunk_pd_integral_limit_linear_mps,
                integral_limit_angular_rps=self.action_chunk_pd_integral_limit_angular_rps,
            ),
        )

    def tolerances(self, phase: str) -> MotionTolerances:
        """Return the tolerances of ``arm``, ``pick``, ``lift`` or ``place`` motions."""
        return MotionTolerances(
            getattr(self, f'{phase}_position_tolerance_m'),
            getattr(self, f'{phase}_xy_position_tolerance_m'),
            getattr(self, f'{phase}_rotation_tolerance_rad'),
        )

    def transport_tolerances(self) -> MotionTolerances:
        """Return the tolerances of the placement transport via point."""
        return MotionTolerances(
            self.placement_transport_position_tolerance_m,
            self.placement_transport_xy_tolerance_m,
            self.placement_transport_rotation_tolerance_rad,
        )


def declare_runtime_parameters(node: Node) -> None:
    """Declare the request and status parameters shared with the operator panel."""
    for name, default in {**REQUEST_PARAMETERS, **STATUS_PARAMETERS}.items():
        node.declare_parameter(name, default)


def _value(node: Node, name: str):
    try:
        return node.get_parameter(name).value
    except ParameterUninitializedException:
        return None


def _coerce(value, default):
    """Convert a ROS parameter value to the type of the dataclass default."""
    if value is None:
        return default
    if isinstance(default, bool):
        return bool(value)
    if isinstance(default, int):
        return int(value)
    if isinstance(default, float):
        return float(value)
    if isinstance(default, tuple):
        return tuple(float(item) for item in value)
    return str(value)
