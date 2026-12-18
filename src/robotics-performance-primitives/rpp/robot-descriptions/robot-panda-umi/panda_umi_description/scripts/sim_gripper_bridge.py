#!/usr/bin/env python3
# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Drive the simulated gripper from the Franka gripper topics the robot stack uses.

The command is the total jaw width in metres (0 closed, 0.08 open). The simulated fingers
are position controlled per finger, so each finger receives half of the width. Feedback
is published as franka_continuous_gripper_msgs/GripperState, as the Franka hand does.
``is_grasped`` is set when a closing finger has stopped short of its command, which is
how a hand reports an object between its fingers. The stop service holds the fingers where
they are, as the Franka hand does.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from std_msgs.msg import Float64, Float64MultiArray

from franka_continuous_gripper_msgs.msg import GripperState

MAX_FINGER_POSITION_M = 0.04
MAX_WIDTH_M = 0.08
EFFORT_DEADBAND_N = 1.0
STOPPED_MODE = 0
POSITION_MODE = 1
EFFORT_MODE = 3
GRASP_MARGIN_M = 0.002
MOVING_VELOCITY_RAD_S = 1.0e-3


class SimGripperBridge(Node):
    """Map the Franka gripper command and state topics onto the simulated fingers."""

    def __init__(self) -> None:
        """Create the command bridge and the state publisher."""
        super().__init__('sim_gripper_bridge')
        self._prefix = str(self.declare_parameter('joint_prefix', 'panda_umi_fr3_').value)
        self._command = 0.0
        self._active_mode = POSITION_MODE
        self._commanded_effort = 0.0
        self._finger_position = None
        self._finger_velocity = 0.0
        self._controller = self.create_publisher(
            Float64MultiArray,
            str(self.declare_parameter(
                'controller_topic',
                '/panda_umi/gripper_forward_position_controller/commands').value),
            10)
        self._state = self.create_publisher(
            GripperState,
            str(self.declare_parameter('state_topic', '/panda_umi/franka_gripper/state').value),
            10)
        self.create_subscription(
            Float64,
            str(self.declare_parameter(
                'command_topic', '/panda_umi/franka_gripper/command/position').value),
            self._on_command, 10)
        self.create_subscription(
            Float64,
            str(self.declare_parameter(
                'effort_topic', '/panda_umi/franka_gripper/command/effort').value),
            self._on_effort, 10)
        self.create_subscription(
            JointState,
            str(self.declare_parameter('joint_states_topic', '/panda_umi/joint_states').value),
            self._on_joint_states, qos_profile_sensor_data)
        self.create_service(
            Trigger,
            str(self.declare_parameter('stop_service', '/panda_umi/franka_gripper/stop').value),
            self._on_stop)
        self.create_timer(0.02, self._publish_state)

    def _on_command(self, message: Float64) -> None:
        value = float(message.data)
        if not math.isfinite(value):
            return
        self._command = min(max(value, 0.0), MAX_WIDTH_M)
        self._active_mode = POSITION_MODE
        self._commanded_effort = 0.0
        finger = min(self._command / 2.0, MAX_FINGER_POSITION_M)
        self._controller.publish(Float64MultiArray(data=[finger]))

    def _on_effort(self, message: Float64) -> None:
        effort = float(message.data)
        if not math.isfinite(effort):
            return
        if effort > EFFORT_DEADBAND_N:
            self._command = 0.0
            self._active_mode = EFFORT_MODE
            self._commanded_effort = effort
            self._controller.publish(Float64MultiArray(data=[0.0]))
            return
        if effort < -EFFORT_DEADBAND_N:
            self._command = MAX_WIDTH_M
            self._active_mode = EFFORT_MODE
            self._commanded_effort = 0.0
            self._controller.publish(Float64MultiArray(data=[MAX_FINGER_POSITION_M]))
            return
        self._active_mode = STOPPED_MODE
        self._commanded_effort = 0.0
        if self._finger_position is not None:
            self._command = min(max(2.0 * self._finger_position, 0.0), MAX_WIDTH_M)
            self._controller.publish(Float64MultiArray(data=[self._finger_position]))

    def _on_stop(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        if self._finger_position is None:
            response.success = False
            response.message = 'no finger state yet'
            return response
        self._command = min(max(2.0 * self._finger_position, 0.0), MAX_WIDTH_M)
        self._active_mode = STOPPED_MODE
        self._commanded_effort = 0.0
        self._controller.publish(Float64MultiArray(data=[self._finger_position]))
        response.success = True
        response.message = f'holding at {self._command:.4f} m'
        return response

    def _on_joint_states(self, message: JointState) -> None:
        positions = dict(zip(message.name, message.position))
        velocities = dict(zip(message.name, message.velocity))
        name = f'{self._prefix}finger_joint1'
        if name in positions:
            self._finger_position = float(positions[name])
            self._finger_velocity = float(velocities.get(name, 0.0))

    def _publish_state(self) -> None:
        if self._finger_position is None:
            return
        # The simulated fingers can overshoot their limits by float error; the hardware never
        # reports a width outside [0, max_width].
        width = min(max(2.0 * self._finger_position, 0.0), MAX_WIDTH_M)
        moving = abs(self._finger_velocity) > MOVING_VELOCITY_RAD_S
        message = GripperState()
        message.stamp = self.get_clock().now().to_msg()
        message.position = width
        message.velocity = 2.0 * self._finger_velocity
        message.commanded_effort = self._commanded_effort
        message.max_width = MAX_WIDTH_M
        message.is_grasped = (
            not moving and width > self._command + GRASP_MARGIN_M and self._command < MAX_WIDTH_M)
        message.active_mode = self._active_mode
        message.moving = moving
        self._state.publish(message)


def main() -> None:
    """Run the bridge until shutdown."""
    rclpy.init()
    rclpy.spin(SimGripperBridge())


if __name__ == '__main__':
    main()
