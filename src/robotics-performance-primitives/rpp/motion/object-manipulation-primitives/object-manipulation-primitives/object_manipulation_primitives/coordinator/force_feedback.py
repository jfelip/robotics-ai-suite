# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Filtered, tared end-effector wrench used to detect contact while placing."""

import threading
from collections.abc import Callable
from dataclasses import dataclass

import numpy as np
from geometry_msgs.msg import WrenchStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

FILTER_PERIOD_SEC = 0.01
FORCE_LOG_PERIOD_SEC = 0.25
WRENCH_QOS = QoSProfile(
    depth=1, durability=DurabilityPolicy.VOLATILE, reliability=ReliabilityPolicy.BEST_EFFORT)


@dataclass(frozen=True)
class ForceFeedbackSettings:
    """Topics and filter settings of the force feedback."""

    wrench_topic: str
    zeroed_wrench_topic: str
    startup_tare_samples: int
    filter_time_constant_sec: float
    feedback_timeout_sec: float


class ForceFeedback:
    """Low-pass filter the external wrench at 100 Hz and subtract a tare.

    The subscription and the filter timer run on their own node and thread, so
    a busy coordinator does not delay contact detection. The first
    ``startup_tare_samples`` wrenches set the initial tare.
    """

    def __init__(
        self,
        settings: ForceFeedbackSettings,
        clock: Callable[[], float],
        stamp: Callable,
        logger,
    ) -> None:
        """Start the feedback node, its subscription, its filter timer and its thread.

        Args:
            settings: Topics and filter settings.
            clock: Time source in seconds, the coordinator's ROS clock.
            stamp: Returns the header stamp of the published zeroed wrench.
            logger: Logger of the coordinator.
        """
        self._settings = settings
        self._now = clock
        self._stamp = stamp
        self._logger = logger
        self._lock = threading.Lock()
        self._pending_wrench = np.zeros(6)
        self._pending_time = 0.0
        self._tare_sum = np.zeros(6)
        self._tare_count = 0
        self._tare_complete = False
        self._baseline = np.zeros(6)
        self._filtered = np.zeros(6)
        self._zeroed = np.zeros(6)
        self._latest_time = 0.0
        self._last_filter_time = 0.0
        self._last_log_time = float('-inf')
        self._node = Node('manipulation_force_feedback', use_global_arguments=False)
        self._node.create_subscription(
            WrenchStamped, settings.wrench_topic, self._receive, WRENCH_QOS)
        self._publisher = self._node.create_publisher(
            WrenchStamped, settings.zeroed_wrench_topic, WRENCH_QOS)
        self._node.create_timer(FILTER_PERIOD_SEC, self._filter)
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self._node)
        self._thread = threading.Thread(
            target=self._executor.spin, name='manipulation-force-feedback', daemon=True)
        self._thread.start()

    def contact_force_n(self) -> float:
        """Return the fresh tared force magnitude, or 0 when it is stale or untared."""
        with self._lock:
            if not self._tare_complete:
                return 0.0
            zeroed = self._zeroed.copy()
            latest_time = self._latest_time
        now = self._now()
        if now - latest_time > self._settings.feedback_timeout_sec:
            return 0.0
        force = float(np.linalg.norm(zeroed[:3]))
        if now - self._last_log_time >= FORCE_LOG_PERIOD_SEC:
            self._last_log_time = now
            self._logger.info(
                f'Placement tared wrench: force={_vector(zeroed[:3])} N '
                f'torque={_vector(zeroed[3:])} Nm magnitude={force:.3f} N')
        return force

    def tare(self) -> bool:
        """Capture the current filtered wrench as the tare; ``False`` without feedback."""
        with self._lock:
            if not self._tare_complete or self._latest_time <= 0.0:
                return False
            self._baseline = self._filtered.copy()
            self._zeroed = np.zeros(6)
            baseline = self._baseline.copy()
        self._logger.info(
            f'Placement force-torque tare captured: force={_vector(baseline[:3])} N '
            f'torque={_vector(baseline[3:])} Nm')
        return True

    def shutdown(self) -> None:
        """Stop the feedback executor and destroy its node."""
        self._executor.shutdown()
        self._thread.join(timeout=1.0)
        self._node.destroy_node()

    def _receive(self, message: WrenchStamped) -> None:
        """Keep only the newest sample; the timer filters it."""
        force, torque = message.wrench.force, message.wrench.torque
        wrench = np.array((force.x, force.y, force.z, torque.x, torque.y, torque.z), dtype=float)
        with self._lock:
            self._pending_wrench = wrench
            self._pending_time = self._now()
            if self._tare_complete:
                return
            self._tare_sum += wrench
            self._tare_count += 1
            if self._tare_count >= self._settings.startup_tare_samples:
                self._baseline = self._tare_sum / self._tare_count
                self._tare_complete = True

    def _filter(self) -> None:
        with self._lock:
            wrench = self._pending_wrench.copy()
            sample_time = self._pending_time
        if sample_time <= 0.0:
            return
        now = self._now()
        time_constant = self._settings.filter_time_constant_sec
        if self._last_filter_time <= 0.0 or time_constant <= 0.0:
            alpha = 1.0
        else:
            alpha = 1.0 - np.exp(-max(0.0, now - self._last_filter_time) / time_constant)
        with self._lock:
            self._filtered = self._filtered + alpha * (wrench - self._filtered)
            self._zeroed = self._filtered - self._baseline
            zeroed = self._zeroed.copy()
            self._latest_time = sample_time
        self._last_filter_time = now
        self._publish(zeroed)

    def _publish(self, zeroed: np.ndarray) -> None:
        message = WrenchStamped()
        message.header.stamp = self._stamp()
        message.header.frame_id = 'ft_frame'
        wrench = message.wrench
        wrench.force.x, wrench.force.y, wrench.force.z = (float(value) for value in zeroed[:3])
        wrench.torque.x, wrench.torque.y, wrench.torque.z = (float(value) for value in zeroed[3:])
        self._publisher.publish(message)


def _vector(values: np.ndarray) -> str:
    return '[' + ', '.join(f'{value:.3f}' for value in values) + ']'
