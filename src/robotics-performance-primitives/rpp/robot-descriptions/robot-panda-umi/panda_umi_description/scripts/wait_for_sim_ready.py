#!/usr/bin/env python3
# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Wait until the physics simulator publishes /clock and arm joint states.

Used by sim_control.launch.py so ros2_control_node and robot_state_publisher
start as soon as the simulator transport topics are live, rather than relying on
a blind startup timer.
"""

import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_system_default
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState

DEFAULT_SIM_PREFIX = 'physics_sim'
DEFAULT_ROBOT_NAME = 'panda_umi'
DEFAULT_TIMEOUT_S = 300.0
DEFAULT_SETTLE_S = 1.0
SPIN_PERIOD_S = 0.1
LOG_INTERVAL_S = 5.0


class SimReadyWaiter(Node):
    """Subscriber node that tracks when /clock and simulator joint states arrive."""

    def __init__(self, sim_prefix: str, robot_name: str) -> None:
        """Subscribe to /clock and the simulator arm joint-state topic."""
        super().__init__('sim_ready_waiter')
        self.clock_received = False
        self.joint_state_received = False
        prefix = sim_prefix.strip('/')
        self.arm_topic = f'/{prefix}/{robot_name}/arm/joint_states'
        self.create_subscription(Clock, '/clock', self._on_clock, qos_profile_system_default)
        self.create_subscription(
            JointState, self.arm_topic, self._on_joint_state, qos_profile_system_default)

    def _on_clock(self, _msg: Clock) -> None:
        self.clock_received = True

    def _on_joint_state(self, _msg: JointState) -> None:
        self.joint_state_received = True

    @property
    def ready(self) -> bool:
        """Return True once both /clock and simulator arm joint states have arrived."""
        return self.clock_received and self.joint_state_received


def _parse_args(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sim-prefix', default=DEFAULT_SIM_PREFIX)
    parser.add_argument('--robot-name', default=DEFAULT_ROBOT_NAME)
    parser.add_argument('--timeout', type=float, default=DEFAULT_TIMEOUT_S)
    parser.add_argument('--settle', type=float, default=DEFAULT_SETTLE_S)
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    """Block until /clock and simulator arm joint states are live, or timeout."""
    args = _parse_args(sys.argv[1:] if argv is None else argv)
    rclpy.init()
    node = SimReadyWaiter(args.sim_prefix, args.robot_name)
    start = time.monotonic()
    last_log = start
    node.get_logger().info(
        f'Waiting for simulator readiness (/clock and {node.arm_topic})...')
    try:
        while rclpy.ok() and not node.ready:
            rclpy.spin_once(node, timeout_sec=SPIN_PERIOD_S)
            now = time.monotonic()
            elapsed = now - start
            if args.timeout > 0.0 and elapsed >= args.timeout:
                node.get_logger().error(
                    f'Timed out after {args.timeout:.1f}s waiting for '
                    f'/clock (seen={node.clock_received}) and '
                    f'{node.arm_topic} (seen={node.joint_state_received}).')
                return 1
            if now - last_log >= LOG_INTERVAL_S:
                node.get_logger().info(
                    f'Still waiting ({elapsed:.0f}s): '
                    f'/clock={node.clock_received}, {node.arm_topic}={node.joint_state_received}')
                last_log = now
        if not rclpy.ok():
            return 1
        if args.settle > 0.0:
            time.sleep(args.settle)
        elapsed = time.monotonic() - start
        node.get_logger().info(
            f'Simulator transport ready after {elapsed:.1f}s; starting simulated ros2_control.')
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
