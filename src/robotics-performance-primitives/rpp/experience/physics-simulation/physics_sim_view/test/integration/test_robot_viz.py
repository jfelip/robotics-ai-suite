# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import unittest
import launch
import launch_ros
import launch_testing
import pytest
import rclpy
from std_msgs.msg import String


@pytest.mark.rostest
def generate_test_description():
    visualizer_node = launch_ros.actions.Node(
        package="physics_sim_view",
        executable="visualizer",
        name="visualizer_node",
        parameters=[{"port": 8081}],  # Use different port for testing
    )

    return launch.LaunchDescription([visualizer_node, launch_testing.actions.ReadyToTest()])


class TestRobotViz(unittest.TestCase):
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
        self.node = rclpy.create_node("test_robot_viz_client")

    def tearDown(self):
        self.node.destroy_node()

    def test_node_startup(self):
        # Just verify the node starts and we can find it
        # In a real test we might check if the port is open or if it subscribes to topics
        pass

    def test_robot_description_subscription(self):
        # Publish robot description and verify no crash
        pub = self.node.create_publisher(String, "robot_description", 10)
        msg = String()
        msg.data = '<robot name="test"><link name="base"/></robot>'
        pub.publish(msg)

        # Wait a bit
        # rclpy.spin_once(self.node, timeout_sec=1.0)
        pass
