# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""RViz markers for the skipped, executed, current and future part of a chunk."""

from __future__ import annotations

import math
import threading
import time
from typing import Optional

import numpy as np
from geometry_msgs.msg import Point
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import ColorRGBA
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .action_executor import CompiledTrajectory, TrajectorySnapshot
from .kinematics import KinematicChain, RobotModel

Color = tuple[float, float, float, float]

_SKIPPED_COLOR: Color = (0.45, 0.45, 0.45, 0.75)
_EXECUTED_COLOR: Color = (0.2, 0.9, 0.2, 1.0)
_FUTURE_COLOR: Color = (0.2, 0.5, 1.0, 1.0)
_CURRENT_COLOR: Color = (1.0, 0.5, 0.0, 1.0)


def point_at(positions: np.ndarray, position: float) -> np.ndarray:
    """Interpolate a point at fractional action position along a polyline."""
    maximum = len(positions) - 1
    value = max(0.0, min(float(position), float(maximum)))
    index = min(int(math.floor(value)), maximum)
    if index >= maximum:
        return positions[-1]
    phase = value - index
    return positions[index] + phase * (positions[index + 1] - positions[index])


def polyline_between(positions: np.ndarray, start: float, end: float) -> np.ndarray:
    """Return a polyline bounded by two fractional action positions."""
    maximum = float(len(positions) - 1)
    start = max(0.0, min(float(start), maximum))
    end = max(0.0, min(float(end), maximum))
    if end <= start + 1e-12:
        return np.empty((0, 3), dtype=np.float64)

    points = [point_at(positions, start)]
    first_vertex = int(math.floor(start)) + 1
    last_vertex = int(math.floor(end))
    for vertex in range(first_vertex, last_vertex + 1):
        if 0 < vertex < len(positions) and vertex < end + 1e-12:
            points.append(positions[vertex])

    end_point = point_at(positions, end)
    if not np.allclose(points[-1], end_point, atol=1e-12, rtol=0.0):
        points.append(end_point)

    return np.asarray(points, dtype=np.float64)


class TrajectoryVisualizer:
    """Publish the active chunk as RViz markers anchored at the live end effector.

    In joint-velocity mode the Cartesian path is predicted with forward
    kinematics of ``robot_urdf`` from the latest joint state.
    """

    NAMESPACE = "action_trajectory"

    def __init__(
        self,
        node: Node,
        *,
        marker_topic: str,
        base_frame: str,
        end_effector_frame: str,
        joint_state_topic: str,
        action_mode: str,
        action_dt: float,
        robot_urdf: str,
        robot_model_ee_frame: str,
    ) -> None:
        """Load the optional FK model and create the marker and joint-state interfaces."""
        self._node = node
        self._base_frame = base_frame
        self._ee_frame = end_effector_frame
        self._action_mode = action_mode
        self._action_dt = action_dt
        self._joint_state_lock = threading.Lock()
        self._joint_positions: Optional[np.ndarray] = None
        self._marker_chain = self._load_marker_chain(robot_urdf, robot_model_ee_frame)
        self._markers_visible = False
        self._last_tf_warning = 0.0

        self._joint_state_sub = node.create_subscription(
            JointState, joint_state_topic, self._joint_state_callback, 10
        )
        self._marker_pub = node.create_publisher(MarkerArray, marker_topic, 1)
        self._tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self._tf_listener = TransformListener(self._tf_buffer, node, spin_thread=False)

    def publish(self, snapshot: TrajectorySnapshot) -> None:
        """Publish skipped, executed, current, and future chunk progress."""
        trajectory = snapshot.trajectory
        if trajectory is None:
            return
        current_position = snapshot.trajectory_position
        positions = self._anchored_positions(trajectory, current_position)
        if positions is None:
            return

        execution_start = snapshot.execution_start_position
        if execution_start is None:
            skipped = polyline_between(positions, 0.0, current_position)
            executed = np.empty((0, 3), dtype=np.float64)
        else:
            start = min(execution_start, current_position)
            skipped = polyline_between(positions, 0.0, start)
            executed = polyline_between(positions, start, current_position)
        future = polyline_between(positions, current_position, float(trajectory.length))

        markers = MarkerArray()
        markers.markers.append(self._line_or_delete(0, skipped, _SKIPPED_COLOR))
        markers.markers.append(self._line_or_delete(1, executed, _EXECUTED_COLOR))
        markers.markers.append(self._line_or_delete(2, future, _FUTURE_COLOR))
        markers.markers.append(
            self._sphere_marker(3, point_at(positions, current_position), _CURRENT_COLOR)
        )
        self._marker_pub.publish(markers)
        self._markers_visible = True

    def clear(self) -> None:
        """Delete all executor markers once when execution becomes idle."""
        if not self._markers_visible:
            return
        marker = Marker()
        marker.header.frame_id = self._base_frame
        marker.header.stamp = self._node.get_clock().now().to_msg()
        marker.action = Marker.DELETEALL
        marker_array = MarkerArray()
        marker_array.markers.append(marker)
        self._marker_pub.publish(marker_array)
        self._markers_visible = False

    def marker_deltas(self, actions: np.ndarray) -> Optional[np.ndarray]:
        """Predict per-action end-effector translations of the chunk's actions."""
        if self._action_mode == "task_space_twist":
            # Twist actions are velocities: the displacement of one action is v * dt.
            return np.asarray(actions[:, 0:3], dtype=np.float64) * self._action_dt
        if self._action_mode != "joint_velocity" or self._marker_chain is None:
            return None
        with self._joint_state_lock:
            q = None if self._joint_positions is None else self._joint_positions.copy()
        if q is None:
            return None
        try:
            deltas = np.empty((len(actions), 3), dtype=np.float64)
            current_q = q
            for index, action in enumerate(actions):
                next_q = current_q + np.asarray(action[: len(q)]) * self._action_dt
                current_pose = self._marker_chain.fk_matrix(current_q)
                next_pose = self._marker_chain.fk_matrix(next_q)
                deltas[index] = next_pose[:3, 3] - current_pose[:3, 3]
                current_q = next_q
            return deltas
        except Exception as error:
            self._node.get_logger().warning(
                f"Joint-velocity marker projection failed: {error}"
            )
            return None

    def _anchored_positions(
        self,
        trajectory: CompiledTrajectory,
        current_position: float,
    ) -> Optional[np.ndarray]:
        """Anchor the active point of the predicted XYZ path at the current EE.

        This is intentionally recomputed for every marker update so the active
        point follows the robot while past and future portions retain their
        trajectory-relative positions.
        """
        try:
            transform = self._tf_buffer.lookup_transform(
                self._base_frame,
                self._ee_frame,
                Time(),
                timeout=Duration(seconds=0.005),
            )
        except TransformException as exc:
            now = time.monotonic()
            if now - self._last_tf_warning >= 2.0:
                self._last_tf_warning = now
                self._node.get_logger().warning(
                    f"Cannot anchor action trajectory at observation TF: {exc}"
                )
            return None

        translation = transform.transform.translation
        origin = np.array(
            [translation.x, translation.y, translation.z],
            dtype=np.float64,
        )
        deltas = trajectory.marker_linear_deltas
        if deltas is None and self._action_mode == "joint_velocity":
            deltas = self.marker_deltas(trajectory.actions)
        if deltas is None:
            deltas = trajectory.actions[:, 0:3]
        positions = np.empty((trajectory.length + 1, 3), dtype=np.float64)
        positions[0] = origin
        positions[1:] = origin + np.cumsum(deltas, axis=0)

        # The first actions may already be expired when inference latency is
        # nonzero. Keep the active point coincident with the live end-effector.
        positions += origin - point_at(positions, current_position)
        return positions

    def _joint_state_callback(self, message: JointState) -> None:
        if self._marker_chain is None:
            return
        positions = dict(zip(message.name, message.position, strict=False))
        joint_names = self._marker_chain.model.joint_names
        if any(name not in positions for name in joint_names):
            return
        with self._joint_state_lock:
            self._joint_positions = np.asarray(
                [positions[name] for name in joint_names], dtype=np.float64
            )

    def _load_marker_chain(
        self, urdf_path: str, ee_frame: str
    ) -> Optional[KinematicChain]:
        if self._action_mode != "joint_velocity":
            return None
        urdf_path = urdf_path.strip()
        ee_frame = ee_frame.strip()
        if not urdf_path or not ee_frame:
            self._node.get_logger().warning(
                "Joint-velocity markers disabled: robot_urdf and "
                "robot_model_ee_frame are required"
            )
            return None
        try:
            return KinematicChain(RobotModel.from_urdf(urdf_path, ee_frame))
        except Exception as error:
            self._node.get_logger().warning(
                f"Joint-velocity markers disabled: cannot load robot model: {error}"
            )
            return None

    def _new_marker(self, marker_id: int, action: int) -> Marker:
        marker = Marker()
        marker.header.frame_id = self._base_frame
        marker.header.stamp = self._node.get_clock().now().to_msg()
        marker.ns = self.NAMESPACE
        marker.id = marker_id
        marker.action = action
        return marker

    def _line_or_delete(self, marker_id: int, points: np.ndarray, color: Color) -> Marker:
        """Create a line marker or delete its previous instance when empty."""
        if len(points) < 2:
            return self._new_marker(marker_id, Marker.DELETE)
        marker = self._new_marker(marker_id, Marker.ADD)
        marker.type = Marker.LINE_STRIP
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.006
        marker.color = ColorRGBA(r=color[0], g=color[1], b=color[2], a=color[3])
        marker.points = [
            Point(x=float(point[0]), y=float(point[1]), z=float(point[2]))
            for point in points
        ]
        return marker

    def _sphere_marker(self, marker_id: int, position: np.ndarray, color: Color) -> Marker:
        """Create the marker for the currently active point in the chunk."""
        marker = self._new_marker(marker_id, Marker.ADD)
        marker.type = Marker.SPHERE
        marker.pose.position.x = float(position[0])
        marker.pose.position.y = float(position[1])
        marker.pose.position.z = float(position[2])
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.0125
        marker.scale.y = 0.0125
        marker.scale.z = 0.0125
        marker.color = ColorRGBA(r=color[0], g=color[1], b=color[2], a=color[3])
        return marker
