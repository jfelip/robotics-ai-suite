# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import rclpy
import rclpy.qos
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectory
from typing import Dict, Any

class CommandPublisher:
    def __init__(self, node: Node):
        self._node = node
        self._publishers: Dict[str, Any] = {} # controller_name -> publisher

    def register_controller(self, name: str, type_name: str):
        if name in self._publishers:
            return

        topic = f"/{name}/commands"
        msg_type = None

        if "JointGroupPositionController" in type_name:
            msg_type = Float64MultiArray
        elif "JointGroupVelocityController" in type_name:
            msg_type = Float64MultiArray
        elif "JointGroupEffortController" in type_name:
            msg_type = Float64MultiArray
        elif "JointTrajectoryController" in type_name:
            msg_type = JointTrajectory
            topic = f"/{name}/joint_trajectory"
        
        if msg_type:
            self._publishers[name] = self._node.create_publisher(msg_type, topic, rclpy.qos.qos_profile_system_default)

    def publish(self, controller_name: str, msg: Any):
        if controller_name in self._publishers:
            self._publishers[controller_name].publish(msg)
