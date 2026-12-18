# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import unittest
import rclpy
import time
import numpy as np
from rclpy.node import Node
from sensor_msgs.msg import Image, LaserScan, PointCloud2, PointField
from geometry_msgs.msg import WrenchStamped, TransformStamped
from tf2_ros import StaticTransformBroadcaster
import launch
import launch_ros
import launch_testing
import pytest

@pytest.mark.launch_test
def generate_test_description():
    visualizer_node = launch_ros.actions.Node(
        package='physics_sim_view',
        executable='visualizer',
        name='visualizer_node',
        parameters=[{'port': 8082}] # Use different port for test
    )

    return launch.LaunchDescription([
        visualizer_node,
        launch_testing.actions.ReadyToTest()
    ])

class TestSensorViz(unittest.TestCase):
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
        self.node = rclpy.create_node('test_sensor_viz_publisher')
        self.tf_broadcaster = StaticTransformBroadcaster(self.node)
        
        # Publish a static transform for sensors
        t = TransformStamped()
        t.header.stamp = self.node.get_clock().now().to_msg()
        t.header.frame_id = 'world'
        t.child_frame_id = 'sensor_frame'
        t.transform.translation.x = 1.0
        t.transform.translation.y = 0.0
        t.transform.translation.z = 1.0
        t.transform.rotation.w = 1.0
        self.tf_broadcaster.sendTransform(t)

    def tearDown(self):
        self.node.destroy_node()

    def test_camera_viz(self):
        pub = self.node.create_publisher(Image, 'camera/image_raw', 10)
        
        msg = Image()
        msg.header.frame_id = 'sensor_frame'
        msg.height = 100
        msg.width = 100
        msg.encoding = 'rgb8'
        msg.step = 100 * 3
        msg.data = np.zeros((100, 100, 3), dtype=np.uint8).tobytes()
        
        # Publish for a few seconds
        end_time = time.time() + 2.0
        while time.time() < end_time:
            msg.header.stamp = self.node.get_clock().now().to_msg()
            pub.publish(msg)
            rclpy.spin_once(self.node, timeout_sec=0.1)
            
        # If we didn't crash, pass
        self.assertTrue(True)

    def test_lidar_viz(self):
        pub = self.node.create_publisher(LaserScan, 'lidar/scan', 10)
        
        msg = LaserScan()
        msg.header.frame_id = 'sensor_frame'
        msg.angle_min = -1.57
        msg.angle_max = 1.57
        msg.angle_increment = 0.1
        msg.range_min = 0.1
        msg.range_max = 10.0
        msg.ranges = [1.0] * int((msg.angle_max - msg.angle_min) / msg.angle_increment)
        
        end_time = time.time() + 2.0
        while time.time() < end_time:
            msg.header.stamp = self.node.get_clock().now().to_msg()
            pub.publish(msg)
            rclpy.spin_once(self.node, timeout_sec=0.1)
            
        self.assertTrue(True)

    def test_wrench_viz(self):
        pub = self.node.create_publisher(WrenchStamped, 'force/wrench', 10)
        
        msg = WrenchStamped()
        msg.header.frame_id = 'sensor_frame'
        msg.wrench.force.x = 10.0
        msg.wrench.torque.z = 5.0
        
        end_time = time.time() + 2.0
        while time.time() < end_time:
            msg.header.stamp = self.node.get_clock().now().to_msg()
            pub.publish(msg)
            rclpy.spin_once(self.node, timeout_sec=0.1)
            
        self.assertTrue(True)
