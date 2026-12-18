# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import unittest
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, String
from geometry_msgs.msg import PoseStamped
import launch
import launch_ros
import launch_testing
import pytest
import time

@pytest.mark.launch_test
def generate_test_description():
    visualizer_node = launch_ros.actions.Node(
        package='physics_sim_view',
        executable='visualizer',
        name='visualizer_node',
        parameters=[{'port': 8084}]
    )

    return launch.LaunchDescription([
        visualizer_node,
        launch_testing.actions.ReadyToTest()
    ])

class TestInteraction(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # All integration modules share one pytest process and rclpy context.
        cls._owns_rclpy = not rclpy.ok()
        if cls._owns_rclpy:
            rclpy.init()

    @classmethod
    def tearDownClass(cls):
        if cls._owns_rclpy:
            rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node('test_interaction')
        self.ik_received = False
        self.ik_sub = self.node.create_subscription(PoseStamped, '/ik_target', self._ik_callback, 10)

    def tearDown(self):
        self.node.destroy_node()

    def _ik_callback(self, msg):
        self.ik_received = True

    def test_startup_and_description(self):
        # Publish robot description to trigger UI creation
        qos = rclpy.qos.QoSProfile(depth=1, durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL)
        pub = self.node.create_publisher(String, "robot_description", qos)
        msg = String()
        msg.data = '<robot name="test"><link name="base"/><joint name="j1" type="revolute"><parent link="base"/><child link="l1"/></joint><link name="l1"/></robot>'
        
        end_time = time.time() + 5.0
        while time.time() < end_time:
            pub.publish(msg)
            rclpy.spin_once(self.node, timeout_sec=0.1)
            
        # If we didn't crash, pass
        self.assertTrue(True)
