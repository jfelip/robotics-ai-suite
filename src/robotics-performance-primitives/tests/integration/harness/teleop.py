# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Teleop-like waypoint driver: stream a saturated P twist toward a target pose.

The driver acts like an operator holding a teleop device. It reads the
end-effector pose, and streams a twist toward the waypoint on PEG's twist input.
PEG then shapes the motion under its constraints. A reachable waypoint must be
reached within its time budget. An unreachable one is held for a fixed time
while PEG keeps the arm at the constraint boundary.
"""

import time
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, List, Optional, Tuple

import numpy as np

from harness.geometry import angle_between, quat_conjugate, quat_multiply, rotation_vector

# Republish period of the teleop markers (s): the viewer does not need the stream rate.
MARKER_PERIOD_S = 0.1


@dataclass
class TeleopGains:
    """Control law and stream rate of the driver."""

    rate_hz: float = 100.0
    linear_gain: float = 2.0
    angular_gain: float = 2.0
    max_linear_speed: float = 0.15
    max_angular_speed: float = 0.5
    settle_s: float = 3.0
    blocked_hold_s: float = 6.0
    engage_dwell_s: float = 1.5

    @classmethod
    def from_config(cls, config: Dict[str, Any]) -> 'TeleopGains':
        """Gains from the ``teleop`` section of the thresholds."""
        return cls(**{key: float(value) for key, value in config.items()})


def saturate(vector: np.ndarray, limit: float) -> np.ndarray:
    """The vector scaled down to the limit norm when it is longer."""
    norm = float(np.linalg.norm(vector))
    return vector * (limit / norm) if norm > limit > 0.0 else vector


def twist_command(position: np.ndarray, orientation: np.ndarray,
                  target_position: np.ndarray, target_orientation: np.ndarray,
                  gains: TeleopGains) -> Tuple[np.ndarray, np.ndarray]:
    """Linear and angular velocity toward the target, both in the base frame.

    The angular term is the rotation vector of target * current^-1, so it turns
    the current orientation onto the target about base-frame axes.
    """
    linear = saturate(gains.linear_gain * (np.asarray(target_position) - position),
                      gains.max_linear_speed)
    error = rotation_vector(quat_multiply(target_orientation, quat_conjugate(orientation)))
    angular = saturate(gains.angular_gain * error, gains.max_angular_speed)
    return linear, angular


# A waypoint that has not finished after this many times its simulation-time budget (wall
# seconds) is cut short and reported: the simulator is then paused or far too slow.
WALL_GUARD_FACTOR = 20.0


def time_budget(distance: float, angle: float, expect: str, gains: TeleopGains) -> float:
    """Simulation seconds the driver streams toward a waypoint.

    A reachable waypoint gets twice the travel time at the speed caps plus the
    settle time. An unreachable one is held for ``blocked_hold_s``.
    """
    if expect == 'blocked':
        return gains.blocked_hold_s
    travel = max(distance / gains.max_linear_speed, angle / gains.max_angular_speed)
    return 2.0 * travel + gains.settle_s


def first_reached(samples: List[Tuple[Any, ...]],
                  target_position: np.ndarray, target_orientation: np.ndarray,
                  position_tolerance: float, orientation_tolerance: float
                  ) -> Optional[float]:
    """Time of the first sample within both tolerances of the target, or None.

    Samples are (time, position, orientation, ...): extra fields are ignored.
    """
    for stamp, position, orientation, *_ in samples:
        if (np.linalg.norm(position - target_position) <= position_tolerance
                and angle_between(orientation, target_orientation) <= orientation_tolerance):
            return stamp
    return None


@dataclass
class WaypointRun:
    """What the driver streamed and saw on one waypoint."""

    start: float
    end: float
    target_position: np.ndarray
    target_orientation: np.ndarray
    expect: str
    # (arrival time, position, orientation, TF stamp): the TF stamp times the
    # motion, since transforms from another host arrive in bursts.
    samples: List[Tuple[float, np.ndarray, np.ndarray, float]] = field(default_factory=list)
    commands: List[Tuple[float, np.ndarray]] = field(default_factory=list)
    reached_at: Optional[float] = None
    stream_end: float = 0.0
    # Simulation seconds the waypoint took, from the TF stamps; the budget is in this clock.
    sim_elapsed: float = 0.0
    # The simulation-time budget was not reached within the wall-clock guard.
    wall_guard: bool = False
    final_error_m: float = float('nan')
    final_error_rad: float = float('nan')


class TeleopDriver:
    """Streams twists on PEG's input from end-effector poses read from TF.

    Args:
        ros: The harness ROS client.
        topic: PEG's twist input (``geometry_msgs/TwistStamped``).
        base_frame: Frame of the twist and the waypoints (PEG's base frame).
        ee_frame: The end-effector frame PEG controls.
        gains: Control law and rate.
    """

    def __init__(self, ros: Any, topic: str, base_frame: str, ee_frame: str,
                 gains: TeleopGains, marker_topic: Optional[str] = None,
                 marker_horizon_s: float = 0.5) -> None:
        from geometry_msgs.msg import TwistStamped  # noqa: PLC0415 (ROS only when live)
        from visualization_msgs.msg import MarkerArray  # noqa: PLC0415
        self._twist_type = TwistStamped
        self._ros = ros
        self._publisher = ros.node.create_publisher(TwistStamped, topic, 10)
        self._marker_type = MarkerArray
        self._marker_publisher = (
            ros.node.create_publisher(MarkerArray, marker_topic, 1) if marker_topic else None)
        self._marker_horizon_s = marker_horizon_s
        self._last_marker = 0.0
        self.base_frame = base_frame
        self.ee_frame = ee_frame
        self.gains = gains

    def ee_pose(self) -> Tuple[np.ndarray, np.ndarray]:
        """End-effector position and xyzw orientation in the base frame."""
        return self._ros.lookup(self.base_frame, self.ee_frame)

    def ee_pose_stamped(self) -> Tuple[float, np.ndarray, np.ndarray]:
        """End-effector pose with the stamp (s) of its transform."""
        return self._ros.lookup_stamped(self.base_frame, self.ee_frame)

    def _publish(self, linear: np.ndarray, angular: np.ndarray) -> None:
        message = self._twist_type()
        message.header.stamp = self._ros.node.get_clock().now().to_msg()
        message.header.frame_id = self.base_frame
        (message.twist.linear.x, message.twist.linear.y,
         message.twist.linear.z) = (float(v) for v in linear)
        (message.twist.angular.x, message.twist.angular.y,
         message.twist.angular.z) = (float(v) for v in angular)
        self._publisher.publish(message)

    def _show_command(self, run: WaypointRun, position: np.ndarray,
                      linear: np.ndarray) -> None:
        """Draw the motion toward the waypoint: the twist and both trajectories.

        The arrow is the linear twist sent. The green line is the executed trajectory: where the
        end effector has been on this waypoint. The blue line is the commanded one: straight from
        where it started to the waypoint. The markers are republished at ``MARKER_PERIOD_S``.
        """
        if self._marker_publisher is None:
            return
        now = time.monotonic()
        if now - self._last_marker < MARKER_PERIOD_S:
            return
        self._last_marker = now
        from geometry_msgs.msg import Point  # noqa: PLC0415
        from std_msgs.msg import ColorRGBA  # noqa: PLC0415
        from visualization_msgs.msg import Marker  # noqa: PLC0415
        start = [float(v) for v in position]
        tip = [float(p + v * self._marker_horizon_s) for p, v in zip(start, linear)]
        target = [float(v) for v in run.target_position]
        executed = [[float(v) for v in sample[1]] for sample in run.samples]
        commanded_from = executed[0] if executed else start

        def header(marker: Any, marker_id: int) -> Any:
            marker.header.frame_id = self.base_frame
            marker.header.stamp = self._ros.node.get_clock().now().to_msg()
            marker.ns = 'teleop_command'
            marker.id = marker_id
            marker.action = Marker.ADD
            return marker

        def line(marker_id: int, points: List[List[float]], color: Tuple[float, ...]) -> Any:
            marker = header(Marker(), marker_id)
            marker.type = Marker.LINE_STRIP
            marker.points = [Point(x=p[0], y=p[1], z=p[2]) for p in points]
            marker.scale.x = 0.004
            marker.color = ColorRGBA(r=color[0], g=color[1], b=color[2], a=1.0)
            return marker

        arrow = header(Marker(), 0)
        arrow.type = Marker.ARROW
        arrow.points = [Point(x=start[0], y=start[1], z=start[2]),
                        Point(x=tip[0], y=tip[1], z=tip[2])]
        arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.01, 0.02, 0.03
        arrow.color = ColorRGBA(r=1.0, g=0.2, b=0.1, a=1.0)
        markers = [
            arrow,
            line(1, executed, (0.1, 0.9, 0.2)),
            line(2, [commanded_from, target], (0.2, 0.4, 1.0)),
        ]
        self._marker_publisher.publish(self._marker_type(markers=markers))

    def _hide_command(self) -> None:
        if self._marker_publisher is None:
            return
        from visualization_msgs.msg import Marker  # noqa: PLC0415
        marker = Marker()
        marker.ns = 'teleop_command'
        marker.action = Marker.DELETEALL
        self._marker_publisher.publish(self._marker_type(markers=[marker]))

    def stop(self, repeats: int = 10) -> None:
        """Send zero twists, so PEG ramps the arm to rest."""
        for _ in range(repeats):
            self._publish(np.zeros(3), np.zeros(3))
            time.sleep(1.0 / self.gains.rate_hz)
        self._hide_command()

    def run(self, target_position: np.ndarray, target_orientation: np.ndarray,
            expect: str, position_tolerance: float, orientation_tolerance: float,
            dwell_s: float = 0.0, on_tick: Optional[Callable[[], None]] = None,
            stop: bool = True, budget_s: Optional[float] = None) -> WaypointRun:
        """Stream toward one waypoint for its time budget.

        A reachable waypoint ends once the end effector has been within both
        tolerances, after ``dwell_s`` more of holding the target (so a 1 Hz
        diagnostics topic sees the arm there). A blocked one runs its full hold.

        With ``stop=False`` the stream is not ended here: the next waypoint takes
        over without a gap. PEG drops its command after a timeout, so a gap
        between waypoints leaves it without a command and into recovery.
        """
        stamp, position, orientation = self.ee_pose_stamped()
        budget = budget_s if budget_s is not None else time_budget(
            float(np.linalg.norm(target_position - position)),
            angle_between(orientation, target_orientation), expect, self.gains)
        run = WaypointRun(start=time.monotonic(), end=0.0,
                          target_position=np.asarray(target_position, float),
                          target_orientation=np.asarray(target_orientation, float),
                          expect=expect)
        period = 1.0 / self.gains.rate_hz
        sim_start = stamp
        wall_limit = run.start + WALL_GUARD_FACTOR * budget
        next_tick = run.start
        reached_stamp: Optional[float] = None
        while True:
            now = time.monotonic()
            stamp, position, orientation = self.ee_pose_stamped()
            run.samples.append((now, position, orientation, stamp))
            if expect == 'reach' and reached_stamp is None and first_reached(
                    run.samples[-1:], run.target_position, run.target_orientation,
                    position_tolerance, orientation_tolerance) is not None:
                reached_stamp = stamp
                run.reached_at = now
            # Budgets, dwell and the end of a waypoint count simulation time, so the same
            # motion gets the same budget on a faster or slower machine.
            sim_deadline = sim_start + budget
            if reached_stamp is not None:
                sim_deadline = min(sim_deadline,
                                   reached_stamp + dwell_s if dwell_s > 0.0 else reached_stamp)
            if stamp >= sim_deadline:
                break
            if now >= wall_limit:
                run.wall_guard = True
                break
            linear, angular = twist_command(position, orientation, run.target_position,
                                            run.target_orientation, self.gains)
            self._publish(linear, angular)
            self._show_command(run, position, linear)
            run.commands.append((now, np.concatenate([linear, angular])))
            if on_tick is not None:
                on_tick()
            next_tick += period
            time.sleep(max(0.0, next_tick - time.monotonic()))
        run.sim_elapsed = stamp - sim_start
        run.stream_end = time.monotonic()
        if stop:
            self.stop()
        run.end = time.monotonic()
        position, orientation = self.ee_pose()
        run.final_error_m = float(np.linalg.norm(position - run.target_position))
        run.final_error_rad = angle_between(orientation, run.target_orientation)
        return run
