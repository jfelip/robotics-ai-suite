# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import unittest
import rclpy
from rclpy.node import Node
from controller_manager_msgs.srv import ListControllers, SwitchController
from controller_manager_msgs.msg import ControllerState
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
        parameters=[{'port': 8083}]
    )

    return launch.LaunchDescription([
        visualizer_node,
        launch_testing.actions.ReadyToTest()
    ])

class TestControllerViz(unittest.TestCase):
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
        self.node = rclpy.create_node('test_controller_manager')
        
        # Mock Services
        self.list_srv = self.node.create_service(ListControllers, '/controller_manager/list_controllers', self._list_callback)
        self.switch_srv = self.node.create_service(SwitchController, '/controller_manager/switch_controller', self._switch_callback)
        
        self.controllers = [
            ControllerState(name="joint_traj_controller", state="active", type="joint_trajectory_controller/JointTrajectoryController"),
            ControllerState(name="forward_position_controller", state="inactive", type="position_controllers/JointGroupPositionController")
        ]
        self.list_called = False

    def tearDown(self):
        self.node.destroy_node()

    def _list_callback(self, request, response):
        self.list_called = True
        response.controller = self.controllers
        return response

    def _switch_callback(self, request, response):
        # Update state
        for name in request.start_controllers:
            for c in self.controllers:
                if c.name == name: c.state = "active"
        
        for name in request.stop_controllers:
            for c in self.controllers:
                if c.name == name: c.state = "inactive"
                
        response.ok = True
        return response

    def test_controller_discovery(self):
        # Wait for visualizer to poll
        end_time = time.time() + 5.0
        while time.time() < end_time:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            if self.list_called:
                break
        
        self.assertTrue(self.list_called, "Visualizer did not call list_controllers")
