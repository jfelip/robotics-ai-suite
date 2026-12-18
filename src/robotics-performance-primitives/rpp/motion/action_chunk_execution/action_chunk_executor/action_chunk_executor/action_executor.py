# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Time-aligned execution core for ACT-style delta-pose action chunks."""

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass
from typing import Optional

import numpy as np

ACTION_DIM = 10
TASK_SPACE_TWIST_DIM = 7
JOINT_VELOCITY_DIM = 8
_EPS = 1e-8


@dataclass(frozen=True)
class CompiledTrajectory:
    """Validated, timestamped trajectory with precomputed Cartesian velocities.

    ``actions`` uses the layout ``[dx, dy, dz, rot6d(6), gripper]``. Translation
    and rotation deltas are expressed in the robot base frame. The 6D rotation
    stores the first two rotation-matrix columns.
    """

    actions: np.ndarray
    linear_velocities: np.ndarray
    angular_velocities: np.ndarray
    gripper_commands: np.ndarray
    observation_timestamp: float
    execution_timestamp: float
    received_timestamp: float
    generation: int
    marker_linear_deltas: Optional[np.ndarray] = None

    @property
    def length(self) -> int:
        """Return the number of action slots in the trajectory."""
        return int(self.actions.shape[0])


@dataclass(frozen=True)
class ExecutorCommand:
    """One time-aligned Cartesian command from the active trajectory."""

    linear_velocity: np.ndarray
    angular_velocity: np.ndarray
    joint_velocity: np.ndarray
    gripper: float
    action_index: int
    action_phase: float
    trajectory_age: float
    trajectory_generation: int


@dataclass(frozen=True)
class TrajectorySnapshot:
    """Read-only view of the active trajectory and its temporal progress."""

    trajectory: Optional[CompiledTrajectory]
    action_index: int = 0
    action_phase: float = 0.0
    trajectory_position: float = 0.0
    execution_start_position: Optional[float] = None


def _normalize(vector: np.ndarray) -> np.ndarray:
    """Normalize a 3D vector and reject degenerate rotation representations."""
    norm = float(np.linalg.norm(vector))
    if not math.isfinite(norm) or norm < _EPS:
        raise ValueError("degenerate 6D rotation vector")
    return vector / norm


def rotation_6d_to_matrix(rot6d: np.ndarray) -> np.ndarray:
    """Convert first-two-columns 6D rotation representation to SO(3).

    The two 3D vectors are orthonormalized with Gram-Schmidt and become the
    first two columns of the returned rotation matrix. The third column is
    their right-handed cross product.
    """
    rot6d = np.asarray(rot6d, dtype=np.float64)
    if rot6d.shape != (6,) or not np.all(np.isfinite(rot6d)):
        raise ValueError("6D rotation must contain six finite values")

    column_1 = _normalize(rot6d[:3])
    column_2_raw = rot6d[3:6]
    column_2 = _normalize(column_2_raw - np.dot(column_1, column_2_raw) * column_1)
    column_3 = np.cross(column_1, column_2)

    return np.column_stack((column_1, column_2, column_3))


def rotation_matrix_to_rotvec(matrix: np.ndarray) -> np.ndarray:
    """Return the shortest SO(3) logarithm as an axis-angle rotation vector.

    A quaternion intermediate avoids the numerical singularity of the usual
    ``theta / sin(theta)`` expression near 180 degrees.
    """
    matrix = np.asarray(matrix, dtype=np.float64)
    if matrix.shape != (3, 3) or not np.all(np.isfinite(matrix)):
        raise ValueError("rotation matrix must be finite and 3x3")

    trace = float(np.trace(matrix))
    if trace > 0.0:
        s = math.sqrt(max(trace + 1.0, 0.0)) * 2.0
        qw = 0.25 * s
        qx = (matrix[2, 1] - matrix[1, 2]) / s
        qy = (matrix[0, 2] - matrix[2, 0]) / s
        qz = (matrix[1, 0] - matrix[0, 1]) / s
    else:
        diagonal = np.diag(matrix)
        axis = int(np.argmax(diagonal))
        if axis == 0:
            s = math.sqrt(max(1.0 + matrix[0, 0] - matrix[1, 1] - matrix[2, 2], 0.0)) * 2.0
            qx = 0.25 * s
            qy = (matrix[0, 1] + matrix[1, 0]) / s
            qz = (matrix[0, 2] + matrix[2, 0]) / s
            qw = (matrix[2, 1] - matrix[1, 2]) / s
        elif axis == 1:
            s = math.sqrt(max(1.0 + matrix[1, 1] - matrix[0, 0] - matrix[2, 2], 0.0)) * 2.0
            qx = (matrix[0, 1] + matrix[1, 0]) / s
            qy = 0.25 * s
            qz = (matrix[1, 2] + matrix[2, 1]) / s
            qw = (matrix[0, 2] - matrix[2, 0]) / s
        else:
            s = math.sqrt(max(1.0 + matrix[2, 2] - matrix[0, 0] - matrix[1, 1], 0.0)) * 2.0
            qx = (matrix[0, 2] + matrix[2, 0]) / s
            qy = (matrix[1, 2] + matrix[2, 1]) / s
            qz = 0.25 * s
            qw = (matrix[1, 0] - matrix[0, 1]) / s

    quaternion = np.array([qw, qx, qy, qz], dtype=np.float64)
    quaternion = _normalize_quaternion(quaternion)

    # q and -q represent the same orientation. Select the representation with
    # non-negative scalar part to obtain the shortest rotation in [0, pi].
    if quaternion[0] < 0.0:
        quaternion = -quaternion

    vector = quaternion[1:]
    vector_norm = float(np.linalg.norm(vector))
    if vector_norm < _EPS:
        return 2.0 * vector

    angle = 2.0 * math.atan2(vector_norm, float(quaternion[0]))
    return vector * (angle / vector_norm)


def _normalize_quaternion(quaternion: np.ndarray) -> np.ndarray:
    """Normalize a quaternion represented as ``[w, x, y, z]``."""
    norm = float(np.linalg.norm(quaternion))
    if not math.isfinite(norm) or norm < _EPS:
        raise ValueError("invalid quaternion generated from rotation matrix")
    return quaternion / norm


class ActionExecutor:
    """Thread-safe receding-horizon executor for timestamped delta-pose chunks.

    Time is the source of truth. At every control tick the active action slot is
    computed directly from the configured execution timestamp. Observation-time
    alignment remains available for low-latency producers; reception-time
    alignment lets delayed inference execute the returned horizon continuously.

    Expensive 6D-rotation conversion is performed once on trajectory reception,
    leaving the high-rate ``sample()`` path to perform indexing and optional
    short blending only.
    """

    def __init__(
        self,
        trajectory_rate_hz: float = 15.0,
        clock=time.monotonic,
        blend_time_s: float = 0.0,
        max_future_timestamp_s: float = 0.05,
        max_linear_speed_mps: float = 0.0,
        max_angular_speed_rad_s: float = 0.0,
        action_mode: str = "cartesian_delta_pose",
        execution_timestamp_mode: str = "observation",
    ) -> None:
        """Create the executor and validate static execution parameters.

        Speed limits use ``0.0`` to disable the corresponding validation. When
        enabled, a trajectory exceeding a limit is rejected rather than clamped,
        preserving the semantics of accepted policy outputs.
        """
        if trajectory_rate_hz <= 0.0:
            raise ValueError("trajectory_rate_hz must be > 0")
        if blend_time_s < 0.0:
            raise ValueError("blend_time_s must be >= 0")
        if max_future_timestamp_s < 0.0:
            raise ValueError("max_future_timestamp_s must be >= 0")
        if max_linear_speed_mps < 0.0 or max_angular_speed_rad_s < 0.0:
            raise ValueError("speed limits must be >= 0")

        self.clock = clock
        self.action_dt = 1.0 / float(trajectory_rate_hz)
        self.blend_time_s = float(blend_time_s)
        self.max_future_timestamp_s = float(max_future_timestamp_s)
        self.max_linear_speed_mps = float(max_linear_speed_mps)
        self.max_angular_speed_rad_s = float(max_angular_speed_rad_s)
        if execution_timestamp_mode not in {"observation", "reception"}:
            raise ValueError("execution_timestamp_mode must be 'observation' or 'reception'")
        self.execution_timestamp_mode = execution_timestamp_mode
        if action_mode not in {
            "cartesian_delta_pose",
            "task_space_twist",
            "joint_velocity",
        }:
            raise ValueError(
                "action_mode must be 'cartesian_delta_pose', 'task_space_twist', "
                "or 'joint_velocity'"
            )
        self.action_mode = action_mode

        self._lock = threading.Lock()
        self._trajectory: Optional[CompiledTrajectory] = None
        self._switch_time: Optional[float] = None
        self._pre_switch_command: Optional[ExecutorCommand] = None
        self._last_command: Optional[ExecutorCommand] = None
        self._execution_start_position: Optional[float] = None
        self._generation = 0

    @property
    def action_dimension(self) -> int:
        if self.action_mode == "task_space_twist":
            return TASK_SPACE_TWIST_DIM
        if self.action_mode == "joint_velocity":
            return JOINT_VELOCITY_DIM
        return ACTION_DIM

    def new_trajectory(
        self,
        actions: np.ndarray,
        observation_timestamp: float,
        received_timestamp: Optional[float] = None,
        marker_linear_deltas: Optional[np.ndarray] = None,
    ) -> bool:
        """Validate, precompile, and atomically install a newer trajectory.

        ``observation_timestamp`` is the ROS-clock time of the observation used
        by the policy. ``received_timestamp`` defaults to ``clock()`` and is
        also the execution start time when reception-time alignment is enabled.

        Returns ``False`` for a completely stale or out-of-order trajectory.
        Malformed data raises ``ValueError``.
        """
        now = self.clock() if received_timestamp is None else float(received_timestamp)
        timestamp = float(observation_timestamp)

        if not math.isfinite(now) or not math.isfinite(timestamp):
            raise ValueError("trajectory timestamps must be finite")
        if timestamp - now > self.max_future_timestamp_s:
            raise ValueError(
                f"observation timestamp is {timestamp - now:.3f}s in the future; "
                "producer and executor clocks must share the same ROS time domain"
            )

        actions = self._validate_actions(actions)
        marker_linear_deltas = self._validate_marker_deltas(
            marker_linear_deltas, len(actions)
        )
        duration = len(actions) * self.action_dt
        if self.execution_timestamp_mode == "observation" and now - timestamp >= duration:
            return False
        execution_timestamp = (
            now if self.execution_timestamp_mode == "reception" else timestamp
        )

        # Cheap early rejection avoids compiling an obviously old result.
        with self._lock:
            if self._trajectory is not None and timestamp <= self._trajectory.observation_timestamp:
                return False
            next_generation = self._generation + 1

        linear_velocities, angular_velocities, gripper_commands = self._compile_actions(actions)

        trajectory = CompiledTrajectory(
            actions=self._readonly(actions.copy()),
            linear_velocities=self._readonly(linear_velocities),
            angular_velocities=self._readonly(angular_velocities),
            gripper_commands=self._readonly(gripper_commands),
            observation_timestamp=timestamp,
            execution_timestamp=execution_timestamp,
            received_timestamp=now,
            generation=next_generation,
            marker_linear_deltas=self._readonly(marker_linear_deltas)
            if marker_linear_deltas is not None
            else None,
        )

        with self._lock:
            # A newer chunk may have arrived while this one was being compiled.
            if (
                self._trajectory is not None
                and timestamp <= self._trajectory.observation_timestamp
            ):
                return False

            self._generation += 1
            if self._generation != next_generation:
                # Only possible if another writer changed generation between the
                # two critical sections; retain monotonic generation numbering.
                trajectory = CompiledTrajectory(
                    actions=trajectory.actions,
                    linear_velocities=trajectory.linear_velocities,
                    angular_velocities=trajectory.angular_velocities,
                    gripper_commands=trajectory.gripper_commands,
                    observation_timestamp=trajectory.observation_timestamp,
                    execution_timestamp=trajectory.execution_timestamp,
                    received_timestamp=trajectory.received_timestamp,
                    generation=self._generation,
                    marker_linear_deltas=trajectory.marker_linear_deltas,
                )

            self._pre_switch_command = self._last_command
            self._switch_time = now
            self._execution_start_position = max(
                0.0,
                min(
                    (now - execution_timestamp) / self.action_dt,
                    float(len(actions)),
                ),
            )
            self._trajectory = trajectory

        return True

    def sample(self, now: Optional[float] = None) -> Optional[ExecutorCommand]:
        """Return the command corresponding to ``now`` without side effects in ROS.

        The first successful sample of a newly installed trajectory records the
        actual execution start position. This lets visualization distinguish
        actions that expired before the controller was ready from actions that
        were actually commanded.
        """
        timestamp = self.clock() if now is None else float(now)

        for _ in range(2):
            with self._lock:
                trajectory = self._trajectory
                switch_time = self._switch_time
                pre_switch = self._pre_switch_command

            if trajectory is None:
                return None

            position = (timestamp - trajectory.execution_timestamp) / self.action_dt
            if position < 0.0 or position >= trajectory.length:
                return None

            index = int(math.floor(position))
            phase = position - index
            command = ExecutorCommand(
                linear_velocity=trajectory.linear_velocities[index],
                angular_velocity=trajectory.angular_velocities[index],
                joint_velocity=trajectory.actions[index, :7],
                gripper=float(trajectory.gripper_commands[index]),
                action_index=index,
                action_phase=phase,
                trajectory_age=timestamp - trajectory.execution_timestamp,
                trajectory_generation=trajectory.generation,
            )

            command = self._blend_command(command, pre_switch, switch_time, timestamp)

            with self._lock:
                current = self._trajectory
                if current is None or current.generation != trajectory.generation:
                    continue
                self._last_command = command
                return command

        return None

    def is_finished(self, now: Optional[float] = None) -> bool:
        """Return ``True`` when the active trajectory has fully elapsed."""
        timestamp = self.clock() if now is None else float(now)
        with self._lock:
            trajectory = self._trajectory

        if trajectory is None:
            return True
        return (
            timestamp - trajectory.execution_timestamp
            >= trajectory.length * self.action_dt
        )

    def snapshot(self, now: Optional[float] = None) -> TrajectorySnapshot:
        """Return an immutable view of trajectory timing and execution progress."""
        timestamp = self.clock() if now is None else float(now)
        with self._lock:
            trajectory = self._trajectory
            execution_start = self._execution_start_position

        if trajectory is None:
            return TrajectorySnapshot(trajectory=None)

        position = max(
            0.0,
            min(
                (timestamp - trajectory.execution_timestamp) / self.action_dt,
                float(trajectory.length),
            ),
        )
        index = min(int(math.floor(position)), trajectory.length)
        phase = 0.0 if index >= trajectory.length else position - index

        return TrajectorySnapshot(
            trajectory=trajectory,
            action_index=index,
            action_phase=phase,
            trajectory_position=position,
            execution_start_position=execution_start,
        )

    def current_generation(self) -> int:
        """Return the generation of the newest accepted trajectory."""
        with self._lock:
            return self._generation

    def clear(self, expected_generation: Optional[int] = None) -> bool:
        """Clear the active trajectory, optionally only if its generation matches.

        The generation guard makes shutdown atomic with respect to trajectory
        reception: a freshly installed trajectory can never be erased by a stop
        sequence that started for an older generation.
        """
        with self._lock:
            if self._trajectory is None:
                return True
            if (
                expected_generation is not None
                and self._trajectory.generation != expected_generation
            ):
                return False

            self._trajectory = None
            self._switch_time = None
            self._pre_switch_command = None
            self._last_command = None
            self._execution_start_position = None
            return True

    def _validate_actions(self, actions: np.ndarray) -> np.ndarray:
        """Validate action shape and finite numeric content."""
        actions = np.asarray(actions, dtype=np.float64)
        if actions.ndim != 2 or actions.shape[1] != self.action_dimension:
            raise ValueError(
                f"actions must have shape (N, {self.action_dimension}) for "
                f"{self.action_mode}"
            )
        if len(actions) == 0:
            raise ValueError("trajectory cannot be empty")
        if not np.all(np.isfinite(actions)):
            raise ValueError("trajectory contains NaN or infinite values")
        return actions

    def _compile_actions(
        self,
        actions: np.ndarray,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Precompute base-frame twists and validate optional speed bounds."""
        linear = actions[:, 0:3]
        if self.action_mode == "task_space_twist":
            angular = actions[:, 3:6]
            gripper = actions[:, 6].copy()
        elif self.action_mode == "joint_velocity":
            linear = np.zeros((len(actions), 3), dtype=np.float64)
            angular = np.zeros((len(actions), 3), dtype=np.float64)
            gripper = actions[:, 7].copy()
        else:
            linear = linear / self.action_dt
            angular = self._rotation_6d_batch_to_rotvec(actions[:, 3:9]) / self.action_dt
            gripper = actions[:, 9].copy()

        if self.max_linear_speed_mps > 0.0:
            speed = np.linalg.norm(linear, axis=1)
            if np.any(speed > self.max_linear_speed_mps):
                index = int(np.argmax(speed))
                raise ValueError(
                    f"linear speed {speed[index]:.3f} m/s at action {index} exceeds "
                    f"limit {self.max_linear_speed_mps:.3f} m/s"
                )

        if self.max_angular_speed_rad_s > 0.0:
            speed = np.linalg.norm(angular, axis=1)
            if np.any(speed > self.max_angular_speed_rad_s):
                index = int(np.argmax(speed))
                raise ValueError(
                    f"angular speed {speed[index]:.3f} rad/s at action {index} exceeds "
                    f"limit {self.max_angular_speed_rad_s:.3f} rad/s"
                )

        return linear.copy(), angular.copy(), gripper

    @staticmethod
    def _validate_marker_deltas(
        marker_linear_deltas: Optional[np.ndarray], length: int
    ) -> Optional[np.ndarray]:
        if marker_linear_deltas is None:
            return None
        deltas = np.asarray(marker_linear_deltas, dtype=np.float64)
        if deltas.shape != (length, 3) or not np.all(np.isfinite(deltas)):
            raise ValueError(
                f"marker_linear_deltas must have finite shape ({length}, 3)"
            )
        return deltas.copy()

    @staticmethod
    def _rotation_6d_batch_to_rotvec(rot6d: np.ndarray) -> np.ndarray:
        """Vectorize first-two-columns 6D rotations into rotation vectors.

        This is intentionally performed with NumPy array operations so reception
        of a typical 50-action chunk does not spend milliseconds in a Python
        per-action loop competing with the 250 Hz callback for the GIL.
        """
        first = rot6d[:, 0:3]
        second = rot6d[:, 3:6]

        first_norm = np.linalg.norm(first, axis=1)
        if np.any(first_norm < _EPS):
            index = int(np.flatnonzero(first_norm < _EPS)[0])
            raise ValueError(f"invalid rotation at action {index}: degenerate first column")
        column_1 = first / first_norm[:, None]

        projection = np.sum(column_1 * second, axis=1)
        second_orthogonal = second - projection[:, None] * column_1
        second_norm = np.linalg.norm(second_orthogonal, axis=1)
        if np.any(second_norm < _EPS):
            index = int(np.flatnonzero(second_norm < _EPS)[0])
            raise ValueError(f"invalid rotation at action {index}: collinear first two columns")
        column_2 = second_orthogonal / second_norm[:, None]
        column_3 = np.cross(column_1, column_2)

        matrices = np.stack((column_1, column_2, column_3), axis=2)
        count = len(matrices)
        quaternions = np.empty((count, 4), dtype=np.float64)
        trace = np.trace(matrices, axis1=1, axis2=2)

        positive = trace > 0.0
        if np.any(positive):
            selected = matrices[positive]
            s = np.sqrt(np.maximum(trace[positive] + 1.0, 0.0)) * 2.0
            quaternions[positive, 0] = 0.25 * s
            quaternions[positive, 1] = (selected[:, 2, 1] - selected[:, 1, 2]) / s
            quaternions[positive, 2] = (selected[:, 0, 2] - selected[:, 2, 0]) / s
            quaternions[positive, 3] = (selected[:, 1, 0] - selected[:, 0, 1]) / s

        remaining = ~positive
        if np.any(remaining):
            indices = np.flatnonzero(remaining)
            selected = matrices[remaining]
            dominant = np.argmax(
                np.stack(
                    (selected[:, 0, 0], selected[:, 1, 1], selected[:, 2, 2]),
                    axis=1,
                ),
                axis=1,
            )

            for axis in range(3):
                local_mask = dominant == axis
                if not np.any(local_mask):
                    continue
                global_indices = indices[local_mask]
                matrix = selected[local_mask]

                if axis == 0:
                    s = np.sqrt(
                        np.maximum(
                            1.0 + matrix[:, 0, 0] - matrix[:, 1, 1] - matrix[:, 2, 2],
                            0.0,
                        )
                    ) * 2.0
                    quaternions[global_indices, 0] = (matrix[:, 2, 1] - matrix[:, 1, 2]) / s
                    quaternions[global_indices, 1] = 0.25 * s
                    quaternions[global_indices, 2] = (matrix[:, 0, 1] + matrix[:, 1, 0]) / s
                    quaternions[global_indices, 3] = (matrix[:, 0, 2] + matrix[:, 2, 0]) / s
                elif axis == 1:
                    s = np.sqrt(
                        np.maximum(
                            1.0 + matrix[:, 1, 1] - matrix[:, 0, 0] - matrix[:, 2, 2],
                            0.0,
                        )
                    ) * 2.0
                    quaternions[global_indices, 0] = (matrix[:, 0, 2] - matrix[:, 2, 0]) / s
                    quaternions[global_indices, 1] = (matrix[:, 0, 1] + matrix[:, 1, 0]) / s
                    quaternions[global_indices, 2] = 0.25 * s
                    quaternions[global_indices, 3] = (matrix[:, 1, 2] + matrix[:, 2, 1]) / s
                else:
                    s = np.sqrt(
                        np.maximum(
                            1.0 + matrix[:, 2, 2] - matrix[:, 0, 0] - matrix[:, 1, 1],
                            0.0,
                        )
                    ) * 2.0
                    quaternions[global_indices, 0] = (matrix[:, 1, 0] - matrix[:, 0, 1]) / s
                    quaternions[global_indices, 1] = (matrix[:, 0, 2] + matrix[:, 2, 0]) / s
                    quaternions[global_indices, 2] = (matrix[:, 1, 2] + matrix[:, 2, 1]) / s
                    quaternions[global_indices, 3] = 0.25 * s

        quaternion_norm = np.linalg.norm(quaternions, axis=1)
        if np.any(quaternion_norm < _EPS):
            index = int(np.flatnonzero(quaternion_norm < _EPS)[0])
            raise ValueError(f"invalid rotation at action {index}: quaternion conversion failed")
        quaternions /= quaternion_norm[:, None]
        quaternions[quaternions[:, 0] < 0.0] *= -1.0

        vector = quaternions[:, 1:4]
        vector_norm = np.linalg.norm(vector, axis=1)
        angles = 2.0 * np.arctan2(vector_norm, quaternions[:, 0])
        rotvec = np.empty_like(vector)
        small = vector_norm < _EPS
        rotvec[small] = 2.0 * vector[small]
        rotvec[~small] = vector[~small] * (angles[~small] / vector_norm[~small])[:, None]
        return rotvec

    def _blend_command(
        self,
        command: ExecutorCommand,
        previous: Optional[ExecutorCommand],
        switch_time: Optional[float],
        now: float,
    ) -> ExecutorCommand:
        """Optionally smooth the beginning of a newly installed trajectory."""
        if self.blend_time_s <= 0.0 or previous is None or switch_time is None:
            return command

        age = now - switch_time
        if age < 0.0 or age >= self.blend_time_s:
            return command

        alpha = age / self.blend_time_s
        alpha = alpha * alpha * (3.0 - 2.0 * alpha)
        return ExecutorCommand(
            linear_velocity=(
                (1.0 - alpha) * previous.linear_velocity
                + alpha * command.linear_velocity
            ),
            angular_velocity=(
                (1.0 - alpha) * previous.angular_velocity
                + alpha * command.angular_velocity
            ),
            joint_velocity=command.joint_velocity,
            gripper=command.gripper,
            action_index=command.action_index,
            action_phase=command.action_phase,
            trajectory_age=command.trajectory_age,
            trajectory_generation=command.trajectory_generation,
        )

    @staticmethod
    def _readonly(array: np.ndarray) -> np.ndarray:
        """Mark an owned NumPy array read-only before publishing it to readers."""
        array.setflags(write=False)
        return array
