# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Reactive Cartesian and gripper controller backed by the action-chunk executor.

Every tick reads the end-effector pose from TF, computes a bounded motion toward
the target and publishes a short chunk of Cartesian deltas with the gripper
command on the executor's ``Float64MultiArray`` input. Each chunk row is
``[dx, dy, dz, r00, r10, r20, r01, r11, r21, gripper]`` (a delta translation, the
first two columns of the delta rotation and the normalized gripper opening),
prefixed by one timestamp for the whole chunk.
"""

from dataclasses import dataclass, field
from math import acos, cos, sin

import numpy as np
from franka_continuous_gripper_msgs.msg import GripperState
from geometry_msgs.msg import TransformStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Bool, Float64MultiArray
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException

from object_manipulation_primitives.catalog.models import Pose
from object_manipulation_primitives.clock import ros_time_source
from object_manipulation_primitives.execution.interfaces import (
    ControlResult,
    ControlStatus,
    MotionTolerances,
)
from object_manipulation_primitives.geometry.transforms import pose_matrix

MOTION_PROFILES = ('pd', 's_profile')
# Velocities below these limits count as settled when the target is reached.
SETTLED_LINEAR_SPEED_MPS = 0.01
SETTLED_ANGULAR_SPEED_RPS = 0.03


@dataclass(frozen=True)
class PdGains:
    """Gains of the jerk-limited PID velocity profile (``motion_profile: pd``)."""

    linear_proportional: float = 1.0
    angular_proportional: float = 0.3
    linear_derivative: float = 0.0
    angular_derivative: float = 0.0
    linear_integral: float = 0.1
    angular_integral: float = 0.05
    derivative_filter_time_constant_sec: float = 0.03
    integral_limit_linear_mps: float = 0.01
    integral_limit_angular_rps: float = 0.03

    def validate(self) -> None:
        """Reject negative gains, limits and filter time constants."""
        for name, value in vars(self).items():
            if value < 0.0:
                raise ValueError(f'PD setting {name} must be non-negative')


@dataclass(frozen=True)
class ActionChunkSettings:
    """Topics, frames, limits and tuning of the action-chunk controller."""

    base_frame: str
    end_effector_frame: str
    action_topic: str = '/action_chunk'
    ready_topic: str = '/action_chunk_executor/ready'
    prepare_service: str = '/action_chunk_executor/prepare'
    gripper_state_topic: str = ''
    chunk_length: int = 15
    chunk_rate_hz: float = 15.0
    motion_profile: str = 's_profile'
    max_linear_speed_mps: float = 0.1188
    max_angular_speed_rps: float = 0.594
    tolerances: MotionTolerances = MotionTolerances(0.005, 0.005, 0.05)
    gripper_min_width_m: float = 0.0
    gripper_max_width_m: float = 0.08
    gripper_settle_time_sec: float = 0.5
    gripper_quantization_m: float = 0.01
    stop_ramp_time_sec: float = 0.25
    max_tf_age_sec: float = 0.1
    pd: PdGains = field(default_factory=PdGains)

    def validate(self) -> None:
        """Reject inconsistent frames, choices and limits."""
        if not self.base_frame or not self.end_effector_frame:
            raise ValueError('base_frame and end_effector_frame must be set')
        if self.motion_profile not in MOTION_PROFILES:
            raise ValueError(f'motion_profile must be one of {MOTION_PROFILES}')
        positive = {
            'chunk_length': self.chunk_length,
            'chunk_rate_hz': self.chunk_rate_hz,
            'max_linear_speed_mps': self.max_linear_speed_mps,
            'max_angular_speed_rps': self.max_angular_speed_rps,
            'gripper_settle_time_sec': self.gripper_settle_time_sec,
            'gripper_quantization_m': self.gripper_quantization_m,
            'stop_ramp_time_sec': self.stop_ramp_time_sec,
            'max_tf_age_sec': self.max_tf_age_sec,
        }
        for name, value in positive.items():
            if value <= 0:
                raise ValueError(f'{name} must be positive')
        if self.gripper_max_width_m <= self.gripper_min_width_m:
            raise ValueError('gripper_max_width_m must exceed gripper_min_width_m')
        _validate_tolerances(self.tolerances)
        self.pd.validate()


class ActionChunkMotionController:
    """Drive Cartesian and gripper targets by publishing reactive action chunks.

    One instance serves as both the arm and the gripper port of the primitives,
    because the executor receives arm and gripper commands in the same chunk.
    """

    def __init__(self, node: Node, settings: ActionChunkSettings, tf_buffer: Buffer) -> None:
        """Create the chunk publisher, the executor clients and the feedback inputs."""
        settings.validate()
        self._node = node
        self._settings = settings
        self._now = ros_time_source(node)
        self._tf_buffer = tf_buffer
        self._publisher = node.create_publisher(Float64MultiArray, settings.action_topic, 1)
        ready_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._ready = False
        node.create_subscription(Bool, settings.ready_topic, self._ready_callback, ready_qos)
        self._prepare_client = node.create_client(Trigger, settings.prepare_service)
        self._prepare_future = None
        self._prepare_wait_logged = False
        self._gripper_feedback = bool(settings.gripper_state_topic)
        self._gripper_moving: bool | None = None
        self._gripper_motion_seen = False
        self._gripper_state_received = float('-inf')
        if self._gripper_feedback:
            node.create_subscription(
                GripperState, settings.gripper_state_topic, self._gripper_state_callback, 10)
        self._tolerances = settings.tolerances
        self._velocity_multiplier = 1.0
        self._motion_speed_scale = 1.0
        self._last_tf_warning_time = float('-inf')
        self._target: Pose | None = None
        self._frame_id = ''
        self._deadline = 0.0
        self._decelerating = False
        self._deceleration_started_at = 0.0
        self._deceleration_linear_velocity = np.zeros(3)
        self._deceleration_angular_velocity = np.zeros(3)
        self._reset_error_state()
        self._reset_dynamics()
        self._gripper_command = 0.0
        self._gripper_deadline = 0.0
        self._gripper_command_started = 0.0
        self._chunk_trace_count = 0

    def set_velocity_multiplier(self, multiplier: float) -> None:
        """Set the live multiplier applied to the Cartesian speed limits."""
        if not 0.0 <= multiplier <= 3.0:
            raise ValueError('velocity multiplier must be between 0 and 3')
        self._velocity_multiplier = float(multiplier)

    def set_motion_tolerances(self, tolerances: MotionTolerances) -> None:
        """Set the completion tolerances of the next motion."""
        _validate_tolerances(tolerances)
        self._tolerances = tolerances

    def motion_error(self, frame_id: str) -> tuple[np.ndarray, np.ndarray] | None:
        """Return the active target error as linear and angular vectors."""
        if self._target is None:
            return None
        current = self.current_pose(frame_id)
        if current is None:
            return None
        return self._errors(current)

    def start_pose_motion(self, target: Pose, frame_id: str, timeout_sec: float) -> bool:
        """Begin a target motion from rest if no previous target is active."""
        if timeout_sec <= 0.0 or self._target is not None:
            return False
        self._begin_target(target, frame_id, timeout_sec, 1.0)
        self._decelerating = False
        self._reset_dynamics()
        self._request_prepare()
        return True

    def transition_pose_motion(
        self, target: Pose, frame_id: str, timeout_sec: float, *, speed_scale: float = 1.0
    ) -> bool:
        """Retarget without resetting the velocity and acceleration state."""
        if (
            timeout_sec <= 0.0 or self._target is not None or self._decelerating
            or not 0.0 < speed_scale <= 1.0
        ):
            return False
        self._begin_target(target, frame_id, timeout_sec, speed_scale)
        return True

    def tick_pose_motion(self, stop_on_reach: bool = True) -> ControlResult:
        """Publish one fresh chunk computed from the current end-effector pose.

        Args:
            stop_on_reach: Ramp the velocity down to zero when the target is
                reached; otherwise succeed as soon as the pose is within the
                tolerances, keeping the velocity for the next target.

        Returns:
            The state of the motion after this tick.
        """
        blocked = self._motion_precondition()
        if blocked is not None:
            return blocked
        if self._decelerating:
            return self._tick_deceleration()
        current = self.current_pose(self._frame_id)
        if current is None:
            return ControlResult(ControlStatus.RUNNING, 'Waiting for end-effector pose')
        position_error, rotation_error = self._errors(current)
        if self._reached(position_error, rotation_error):
            if not stop_on_reach:
                self._target = None
                return ControlResult(ControlStatus.SUCCEEDED, progress=100.0)
            return self._begin_deceleration()
        self._publish_chunk(position_error, rotation_error)
        self._previous_position_error = position_error.copy()
        self._previous_rotation_error = rotation_error.copy()
        self._have_error_sample = True
        distance = float(np.linalg.norm(position_error)) + float(np.linalg.norm(rotation_error))
        return ControlResult(
            ControlStatus.RUNNING, progress=max(0.0, min(99.0, 100.0 / (1.0 + distance))))

    def cancel_pose_motion(self) -> None:
        """Publish a zero-motion chunk and clear the motion state."""
        if self._target is not None:
            self._publish_rows([_row(np.zeros(3), np.eye(3), self._gripper_command)]
                               * self._settings.chunk_length)
        self._target = None
        self._decelerating = False
        self._deceleration_started_at = 0.0
        self._deceleration_linear_velocity = np.zeros(3)
        self._deceleration_angular_velocity = np.zeros(3)
        self._deadline = 0.0
        self._reset_error_state()
        self._reset_dynamics()

    def start_gripper_command(
        self, width_m: float, max_effort_n: float, timeout_sec: float
    ) -> bool:
        """Set the gripper opening that every following chunk carries."""
        del max_effort_n  # The executor applies its configured gripper effort.
        settings = self._settings
        if (
            not settings.gripper_min_width_m <= width_m <= settings.gripper_max_width_m
            or timeout_sec <= 0.0 or self._gripper_deadline > self._now()
        ):
            return False
        quantum = settings.gripper_quantization_m
        width_m = min(settings.gripper_max_width_m,
                      max(settings.gripper_min_width_m, round(width_m / quantum) * quantum))
        self._gripper_command = (width_m - settings.gripper_min_width_m) / (
            settings.gripper_max_width_m - settings.gripper_min_width_m)
        self._gripper_command_started = self._now()
        self._gripper_motion_seen = False
        self._gripper_deadline = self._gripper_command_started + min(
            timeout_sec, settings.gripper_settle_time_sec)
        self._request_prepare()
        return True

    def gripper_settled(self) -> bool:
        """Whether the gripper reported it stopped since the last command; True without feedback."""
        if not self._gripper_feedback:
            return True
        return bool(
            self._gripper_motion_seen and self._gripper_moving is False
            and self._gripper_state_received >= self._gripper_command_started)

    def publish_gripper_hold(self) -> None:
        """Republish the current gripper command without arm motion."""
        self._publish_chunk(np.zeros(3), np.zeros(3))

    def tick_gripper_command(self) -> ControlResult:
        """Publish a gripper-only chunk and wait for the gripper to settle."""
        if self._gripper_deadline == 0.0:
            return ControlResult(ControlStatus.FAILED, 'No active gripper command')
        if self._now() >= self._gripper_deadline:
            self._gripper_deadline = 0.0
            if not self._gripper_feedback:
                return ControlResult(ControlStatus.SUCCEEDED)
            message = 'Gripper did not reach a settled state; proceeding'
            self._node.get_logger().warning(message)
            return ControlResult(ControlStatus.SUCCEEDED, message)
        if not self._ready:
            self._request_prepare()
            return ControlResult(
                ControlStatus.RUNNING, 'Waiting for action-chunk executor readiness')
        self.publish_gripper_hold()
        if (
            self._gripper_moving is False
            and self._gripper_state_received >= self._gripper_command_started
        ):
            self._gripper_deadline = 0.0
            return ControlResult(ControlStatus.SUCCEEDED)
        return ControlResult(ControlStatus.RUNNING, 'Sending coordinated gripper command')

    def cancel_gripper_command(self) -> None:
        """Stop waiting for the active gripper command."""
        self._gripper_deadline = 0.0
        self._gripper_command_started = 0.0

    def current_pose(self, frame_id: str) -> Pose | None:
        """Read the latest end-effector transform in ``frame_id``, if it is fresh."""
        try:
            transform: TransformStamped = self._tf_buffer.lookup_transform(
                frame_id, self._settings.end_effector_frame, Time(),
                timeout=Duration(seconds=0.0))
        except TransformException:
            return None
        transform_time = Time.from_msg(transform.header.stamp).nanoseconds * 1e-9
        tf_age = self._now() - transform_time
        if transform_time > 0.0 and tf_age > self._settings.max_tf_age_sec:
            self._warn_stale_tf(tf_age)
            return None
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        return Pose(
            position=(translation.x, translation.y, translation.z),
            orientation_xyzw=(rotation.x, rotation.y, rotation.z, rotation.w),
        )

    def _warn_stale_tf(self, tf_age: float) -> None:
        if self._now() - self._last_tf_warning_time < 1.0:
            return
        self._last_tf_warning_time = self._now()
        self._node.get_logger().warning(
            f'Ignoring stale end-effector TF: age={tf_age:.3f}s '
            f'limit={self._settings.max_tf_age_sec:.3f}s')

    def _begin_target(
        self, target: Pose, frame_id: str, timeout_sec: float, speed_scale: float
    ) -> None:
        self._target = target
        self._frame_id = frame_id
        self._deadline = self._now() + timeout_sec
        self._motion_speed_scale = speed_scale
        self._reset_error_state()

    def _reset_error_state(self) -> None:
        self._previous_position_error = np.zeros(3)
        self._previous_rotation_error = np.zeros(3)
        self._position_error_rate = np.zeros(3)
        self._rotation_error_rate = np.zeros(3)
        self._position_error_integral = np.zeros(3)
        self._rotation_error_integral = np.zeros(3)
        self._have_error_sample = False
        self._last_control_time = self._now()

    def _reset_dynamics(self) -> None:
        self._filtered_position_error_rate = np.zeros(3)
        self._filtered_rotation_error_rate = np.zeros(3)
        self._linear_velocity = np.zeros(3)
        self._angular_velocity = np.zeros(3)
        self._linear_acceleration = np.zeros(3)
        self._angular_acceleration = np.zeros(3)

    def _motion_precondition(self) -> ControlResult | None:
        """Return the result of a tick that cannot command motion, else ``None``."""
        if self._target is None and not self._decelerating:
            return ControlResult(ControlStatus.FAILED, 'No active action-chunk motion')
        if self._now() >= self._deadline:
            self.cancel_pose_motion()
            return ControlResult(ControlStatus.FAILED, 'Action-chunk motion timed out')
        if not self._ready:
            self._request_prepare()
            return ControlResult(
                ControlStatus.RUNNING, 'Waiting for action-chunk executor readiness')
        return None

    def _errors(self, current: Pose) -> tuple[np.ndarray, np.ndarray]:
        assert self._target is not None
        position_error = np.asarray(self._target.position) - np.asarray(current.position)
        rotation = pose_matrix(self._target)[:3, :3] @ pose_matrix(current)[:3, :3].T
        return position_error, _rotation_vector(rotation)

    def _reached(self, position_error: np.ndarray, rotation_error: np.ndarray) -> bool:
        tolerances = self._tolerances
        return bool(
            np.linalg.norm(position_error[:2]) <= tolerances.xy_position_m
            and np.linalg.norm(position_error) <= tolerances.position_m
            and np.linalg.norm(rotation_error) <= tolerances.rotation_rad
        )

    def _settled(self) -> bool:
        return bool(
            np.linalg.norm(self._linear_velocity) <= SETTLED_LINEAR_SPEED_MPS
            and np.linalg.norm(self._angular_velocity) <= SETTLED_ANGULAR_SPEED_RPS
        )

    def _begin_deceleration(self) -> ControlResult:
        self._target = None
        self._decelerating = True
        self._deceleration_started_at = self._now()
        self._deceleration_linear_velocity = self._linear_velocity.copy()
        self._deceleration_angular_velocity = self._angular_velocity.copy()
        self._publish_deceleration_chunk(0.0)
        if (
            np.linalg.norm(self._linear_velocity) <= 1e-3
            and np.linalg.norm(self._angular_velocity) <= 1e-3
        ):
            self._decelerating = False
            return ControlResult(ControlStatus.SUCCEEDED, progress=100.0)
        return ControlResult(ControlStatus.RUNNING, 'Decelerating to target')

    def _tick_deceleration(self) -> ControlResult:
        elapsed = self._now() - self._deceleration_started_at
        self._publish_deceleration_chunk(elapsed)
        if elapsed >= self._settings.stop_ramp_time_sec:
            self._decelerating = False
            return ControlResult(ControlStatus.SUCCEEDED, progress=100.0)
        return ControlResult(ControlStatus.RUNNING, 'Decelerating to target')

    def _gripper_state_callback(self, message: GripperState) -> None:
        self._gripper_moving = bool(message.moving)
        self._gripper_state_received = self._now()
        if self._gripper_moving:
            self._gripper_motion_seen = True

    def _ready_callback(self, message: Bool) -> None:
        was_ready = self._ready
        self._ready = bool(message.data)
        if self._ready and not was_ready:
            self._node.get_logger().info('Action executor ready signal: True')
        if self._ready:
            self._prepare_future = None

    def _request_prepare(self) -> None:
        """Ask the executor to activate its controllers, once per readiness loss."""
        if not self._prepare_client.service_is_ready():
            if not self._prepare_wait_logged:
                self._prepare_wait_logged = True
                self._node.get_logger().warning(
                    'Waiting for action executor prepare service: '
                    f'{self._prepare_client.srv_name}')
            return
        if self._prepare_future is not None:
            return
        self._prepare_wait_logged = False
        self._node.get_logger().info('Requesting action executor preparation')
        self._prepare_future = self._prepare_client.call_async(Trigger.Request())

    def _speed_limits(self) -> tuple[float, float]:
        scale = self._velocity_multiplier * self._motion_speed_scale
        return (self._settings.max_linear_speed_mps * scale,
                self._settings.max_angular_speed_rps * scale)

    def _publish_chunk(self, position_error: np.ndarray, rotation_error: np.ndarray) -> None:
        """Encode a fresh motion horizon for the action-chunk executor."""
        if self._settings.motion_profile == 's_profile':
            self._publish_s_profile_chunk(position_error, rotation_error)
        else:
            self._publish_pd_chunk(position_error, rotation_error)

    def _update_error_rates(
        self, position_error: np.ndarray, rotation_error: np.ndarray, dt: float
    ) -> None:
        """Low-pass filter the error derivatives and accumulate bounded integrals."""
        gains = self._settings.pd
        if self._have_error_sample:
            position_rate = (position_error - self._previous_position_error) / dt
            rotation_rate = (rotation_error - self._previous_rotation_error) / dt
            self._position_error_rate = 0.2 * position_rate + 0.8 * self._position_error_rate
            self._rotation_error_rate = 0.2 * rotation_rate + 0.8 * self._rotation_error_rate
            filter_time = gains.derivative_filter_time_constant_sec
            alpha = 1.0 if filter_time == 0.0 else dt / (filter_time + dt)
            self._filtered_position_error_rate += alpha * (
                self._position_error_rate - self._filtered_position_error_rate)
            self._filtered_rotation_error_rate += alpha * (
                self._rotation_error_rate - self._filtered_rotation_error_rate)
        if np.linalg.norm(position_error) <= 0.05:
            self._position_error_integral += position_error * dt
        if np.linalg.norm(rotation_error) <= 0.3:
            self._rotation_error_integral += rotation_error * dt
        if gains.linear_integral > 0.0:
            self._position_error_integral = _bounded(
                self._position_error_integral,
                gains.integral_limit_linear_mps / gains.linear_integral)
        if gains.angular_integral > 0.0:
            self._rotation_error_integral = _bounded(
                self._rotation_error_integral,
                gains.integral_limit_angular_rps / gains.angular_integral)

    def _publish_pd_chunk(self, position_error: np.ndarray, rotation_error: np.ndarray) -> None:
        """Encode jerk-limited PID velocity commands for the executor horizon."""
        now = self._now()
        dt = max(1e-3, min(0.2, now - self._last_control_time))
        self._last_control_time = now
        self._update_error_rates(position_error, rotation_error, dt)
        gains = self._settings.pd
        linear_limit, angular_limit = self._speed_limits()
        linear_target = _pid_velocity(
            gains.linear_proportional * position_error
            + gains.linear_derivative * self._filtered_position_error_rate,
            gains.linear_integral * self._position_error_integral,
            gains.integral_limit_linear_mps, linear_limit)
        angular_target = _pid_velocity(
            gains.angular_proportional * rotation_error
            + gains.angular_derivative * self._filtered_rotation_error_rate,
            gains.angular_integral * self._rotation_error_integral,
            gains.integral_limit_angular_rps, angular_limit)
        self._linear_velocity, self._linear_acceleration = _jerk_limited_velocity(
            self._linear_velocity, self._linear_acceleration, linear_target, dt,
            max(linear_limit * 4.0, 1e-6), max(linear_limit * 16.0, 1e-6))
        self._angular_velocity, self._angular_acceleration = _jerk_limited_velocity(
            self._angular_velocity, self._angular_acceleration, angular_target, dt,
            max(angular_limit * 4.0, 1e-6), max(angular_limit * 16.0, 1e-6))
        self._linear_velocity = _bounded(self._linear_velocity, linear_limit)
        self._angular_velocity = _bounded(self._angular_velocity, angular_limit)
        rate = self._settings.chunk_rate_hz
        linear = self._linear_velocity / rate
        row = _row(linear, _rotation_from_rotvec(self._angular_velocity / rate),
                   self._gripper_command)
        timestamp = self._publish_rows([row] * self._settings.chunk_length)
        self._trace_chunk(timestamp, linear, self._angular_velocity)

    def _publish_s_profile_chunk(
        self, position_error: np.ndarray, rotation_error: np.ndarray
    ) -> None:
        """Publish a speed-bounded quintic horizon from the latest pose error."""
        linear_limit, angular_limit = self._speed_limits()
        length, rate = self._settings.chunk_length, self._settings.chunk_rate_hz
        duration_sec = max(
            length / rate,
            _quintic_duration(position_error, linear_limit),
            _quintic_duration(rotation_error, angular_limit),
        )
        linear_deltas = _quintic_deltas(position_error, duration_sec, length, rate)
        rotation_deltas = _quintic_deltas(rotation_error, duration_sec, length, rate)
        first_fraction = min(1.0, 1.0 / (duration_sec * rate))
        linear_deltas[0] = first_fraction * position_error
        rotation_deltas[0] = first_fraction * rotation_error
        timestamp = self._publish_rows([
            _row(linear, _rotation_from_rotvec(rotation), self._gripper_command)
            for linear, rotation in zip(linear_deltas, rotation_deltas, strict=True)
        ])
        self._trace_chunk(timestamp, linear_deltas[0], rotation_deltas[0] * rate)

    def _publish_deceleration_chunk(self, elapsed_sec: float) -> None:
        """Publish a quintic velocity ramp down to zero over the stop ramp time."""
        duration = self._settings.stop_ramp_time_sec
        interval = 1.0 / self._settings.chunk_rate_hz
        rows = []
        for index in range(self._settings.chunk_length):
            start = elapsed_sec + index * interval
            end = min(duration, start + interval)
            delta = _quintic_stop_integral(
                self._deceleration_linear_velocity, start, end, duration)
            rotation_delta = _quintic_stop_integral(
                self._deceleration_angular_velocity, start, end, duration)
            rows.append(_row(delta, _rotation_from_rotvec(rotation_delta), self._gripper_command))
        timestamp = self._publish_rows(rows)
        self._trace_chunk(timestamp, rows[0][:3], self._deceleration_angular_velocity)

    def _publish_rows(self, rows: list[np.ndarray]) -> float:
        timestamp = self._node.get_clock().now().nanoseconds * 1e-9
        data = np.asarray(rows, dtype=np.float64).reshape(-1)
        self._publisher.publish(Float64MultiArray(data=[timestamp, *data]))
        return timestamp

    def _trace_chunk(
        self, timestamp: float, first_delta: np.ndarray, angular_velocity: np.ndarray
    ) -> None:
        """Log the first command of each chunk at debug level."""
        self._chunk_trace_count += 1
        linear_velocity = np.asarray(first_delta) * self._settings.chunk_rate_hz
        self._node.get_logger().debug(
            f'Published action chunk #{self._chunk_trace_count} '
            f'profile={self._settings.motion_profile} stamp={timestamp:.6f} '
            f'linear_velocity={np.array2string(linear_velocity, precision=6)} '
            f'angular_velocity={np.array2string(np.asarray(angular_velocity), precision=6)} '
            f'gripper={self._gripper_command:.3f}')


def _validate_tolerances(tolerances: MotionTolerances) -> None:
    if min(tolerances) <= 0.0:
        raise ValueError('motion tolerances must be positive')
    if tolerances.xy_position_m > tolerances.position_m:
        raise ValueError('XY position tolerance cannot exceed position tolerance')


def _row(linear: np.ndarray, rotation: np.ndarray, gripper: float) -> np.ndarray:
    """Return one chunk row from a delta translation, delta rotation and gripper value."""
    return np.concatenate((linear, rotation[:, 0], rotation[:, 1], [gripper]))


def _pid_velocity(
    pd_term: np.ndarray, integral_term: np.ndarray, integral_limit: float, limit: float
) -> np.ndarray:
    """Return the bounded PD velocity plus the separately bounded integral term."""
    return _bounded(
        _bounded(pd_term, limit) + _bounded(integral_term, integral_limit), limit)


def _bounded(vector: np.ndarray, limit: float) -> np.ndarray:
    magnitude = float(np.linalg.norm(vector))
    if magnitude <= limit:
        return vector
    return vector * (limit / magnitude)


def _quintic_profile(value: float) -> float:
    """Return the zero-velocity, zero-acceleration quintic blend value."""
    return 10.0 * value**3 - 15.0 * value**4 + 6.0 * value**5


def _quintic_duration(error: np.ndarray, speed_limit: float) -> float:
    """Return the minimum duration that keeps a quintic below a speed limit."""
    distance = float(np.linalg.norm(error))
    if distance == 0.0:
        return 0.0
    if speed_limit <= 0.0:
        return float('inf')
    return 1.875 * distance / speed_limit


def _quintic_deltas(
    error: np.ndarray, duration_sec: float, chunk_length: int, rate_hz: float
) -> np.ndarray:
    """Sample cumulative quintic progress and return one delta per slot."""
    boundaries = np.minimum(
        np.arange(1, chunk_length + 1, dtype=np.float64) / rate_hz,
        duration_sec,
    )
    progress = np.asarray([
        _quintic_profile(float(boundary / duration_sec))
        for boundary in boundaries
    ])
    return np.diff(np.concatenate(([0.0], progress)))[:, None] * error


def _quintic_stop_integral(
    velocity: np.ndarray, start_sec: float, end_sec: float, duration_sec: float
) -> np.ndarray:
    """Integrate a quintic smoothstep velocity decay over one action slot."""
    start = max(0.0, min(duration_sec, start_sec)) / duration_sec
    end = max(0.0, min(duration_sec, end_sec)) / duration_sec
    integral = (
        (end - start)
        - 2.5 * (end**4 - start**4)
        + 3.0 * (end**5 - start**5)
        - (end**6 - start**6)
    ) * duration_sec
    return np.asarray(velocity) * integral


def _jerk_limited_velocity(
    velocity: np.ndarray,
    acceleration: np.ndarray,
    target: np.ndarray,
    dt: float,
    acceleration_limit: float,
    jerk_limit: float,
) -> tuple[np.ndarray, np.ndarray]:
    """Track a PD velocity target while limiting acceleration and jerk."""
    requested_acceleration = (target - velocity) / dt
    requested_acceleration = _bounded(requested_acceleration, acceleration_limit)
    acceleration_delta = _bounded(
        requested_acceleration - acceleration,
        jerk_limit * dt,
    )
    new_acceleration = acceleration + acceleration_delta
    return velocity + new_acceleration * dt, new_acceleration


def _rotation_vector(matrix: np.ndarray) -> np.ndarray:
    """Return the shortest axis-angle vector for a rotation matrix."""
    angle = acos(max(-1.0, min(1.0, (float(np.trace(matrix)) - 1.0) / 2.0)))
    if angle < 1e-8:
        return np.zeros(3)
    axis = np.array((
        matrix[2, 1] - matrix[1, 2],
        matrix[0, 2] - matrix[2, 0],
        matrix[1, 0] - matrix[0, 1],
    ))
    return axis * (angle / (2.0 * sin(angle)))


def _rotation_from_rotvec(vector: np.ndarray) -> np.ndarray:
    """Return a rotation matrix from an axis-angle vector."""
    angle = float(np.linalg.norm(vector))
    if angle < 1e-8:
        return np.eye(3)
    x, y, z = vector / angle
    skew = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    return (
        np.eye(3)
        + sin(angle) * skew
        + (1.0 - cos(angle)) * (skew @ skew)
    )
