#!/usr/bin/env python3
# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""
ROS2 node for loading collision obstacles from a YAML file.

This node reads the obstacles of a YAML file and sends them to the add_collision
service of one or more IK nodes, then exits. The file has one ``obstacles`` list;
each entry has a ``type`` (sphere, box, cylinder or capsule, default box), a
``position``, an optional ``orientation`` ([qx, qy, qz, qw]) and ``name``, and the
dimensions of its type (``radius``, ``half_extents``, ``length``):

    obstacles:
      - {name: table, type: box, position: [0.5, 0.0, -0.02], half_extents: [0.6, 0.8, 0.02]}
      - {name: post, type: cylinder, position: [0.6, 0.3, 0.3], radius: 0.05, length: 0.6}

Usage:
    ros2 run policy_execution_guardrails collision_constraint_loader_node.py \
        --ros-args \
        -p constraints_file:=/path/to/obstacles.yaml \
        -p target_services:="['/left/add_collision', '/right/add_collision']"
"""

import json
import time
from typing import List

import yaml

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor, ParameterType

from policy_execution_guardrails_msgs.srv import AddCollisionConstraint

# Dimension fields of each obstacle type.
OBSTACLE_SHAPE_FIELDS = {
    "sphere": ("radius",),
    "box": ("half_extents",),
    "cylinder": ("radius", "length"),
    "capsule": ("radius", "length"),
}


def _obstacle(entry: dict, index: int) -> dict:
    obs_type = entry.get("type", "box").lower()
    constraint = {
        "type": obs_type,
        "name": entry.get("name", f"obstacle_{index}"),
        "position": entry["position"],
        "orientation": entry.get("orientation", [0.0, 0.0, 0.0, 1.0]),
    }
    for key in OBSTACLE_SHAPE_FIELDS.get(obs_type, ()):
        constraint[key] = entry[key]
    return constraint


def build_constraints(constraints) -> List[dict]:
    """Return the add_collision definitions of the obstacles of a loaded file."""
    return [_obstacle(entry, index)
            for index, entry in enumerate(constraints.get("obstacles", []))]


class CollisionConstraintLoaderNode(Node):
    """
    Node that loads collision constraints from YAML and sends them to IK nodes.
    """

    def __init__(self):
        super().__init__("collision_constraint_loader")

        self.declare_parameter("constraints_file", "")
        self.declare_parameter("startup_delay", 2.0)
        self.declare_parameter(
            "target_services",
            [""],  # Default with empty string to set type as STRING_ARRAY
            ParameterDescriptor(
                description="List of service names to send constraints to",
                type=ParameterType.PARAMETER_STRING_ARRAY,
            ),
        )
        self.declare_parameter("service_timeout", 5.0)

        self.constraints_file: str = self.get_parameter("constraints_file").value
        self.startup_delay: float = self.get_parameter("startup_delay").value
        self.target_services = [s for s in self.get_parameter("target_services").value if s]
        self.service_timeout: float = self.get_parameter("service_timeout").value

        self.get_logger().info("Collision Constraint Loader initialized")
        self.get_logger().info(f"  Constraints file: {self.constraints_file}")
        self.get_logger().info(f"  Startup delay: {self.startup_delay}s")
        self.get_logger().info(f"  Target services: {self.target_services}")

        self.valid_config = False
        if not self.constraints_file:
            self.get_logger().warning("No constraints file specified. Node will exit.")
        elif not self.target_services:
            self.get_logger().warning("No target services specified. Node will exit.")
        else:
            self.valid_config = True

    def load_constraints(self):
        """Load constraints from file and send to target services."""
        if not self.valid_config:
            return

        self.get_logger().info(f"Waiting {self.startup_delay}s before loading constraints...")
        time.sleep(self.startup_delay)

        self.get_logger().info("Loading collision constraints...")

        try:
            constraints = self.load_yaml_file(self.constraints_file)
        except Exception as e:
            self.get_logger().error(f"Failed to load constraints file: {e}")
            return

        if not constraints:
            self.get_logger().warning("No constraints found in file")
            return

        for service_name in self.target_services:
            self.send_constraints_to_service(service_name, constraints)

        self.get_logger().info("Finished loading collision constraints")

    def load_yaml_file(self, file_path: str) -> dict:
        """Load and parse a YAML file with collision constraints."""
        with open(file_path, "r") as f:
            return yaml.safe_load(f)

    def send_constraints_to_service(self, service_name: str, constraints: dict):
        """
        Send constraints to a specific IK node's add_collision service.

        Args:
            service_name: Full service name (e.g., '/left_arm_peg/add_collision')
            constraints: Dictionary with constraint definitions
        """
        self.get_logger().info(f"Sending constraints to {service_name}")

        add_collision_client = self.create_client(AddCollisionConstraint, service_name)
        try:
            if not add_collision_client.wait_for_service(timeout_sec=self.service_timeout):
                self.get_logger().error(
                    f"Service {service_name} not available after {self.service_timeout}s timeout"
                )
                return

            self.get_logger().info(f"  Service {service_name} is available")

            all_constraints = build_constraints(constraints)
            successful_constraints = 0
            for constraint in all_constraints:
                if self._send_single_constraint(add_collision_client, constraint):
                    successful_constraints += 1
                # Small delay to let server process before next request
                time.sleep(0.1)

            self.get_logger().info(
                f"  Sent {successful_constraints}/{len(all_constraints)} constraints "
                f"to {service_name}"
            )
        finally:
            self.destroy_client(add_collision_client)

    def _send_single_constraint(self, service_client, constraint: dict) -> bool:
        """
        Send a single constraint via service call.

        Args:
            service_client: ROS2 AddCollisionConstraint service client
            constraint: Constraint dictionary

        Returns:
            True if successful
        """
        request = AddCollisionConstraint.Request()
        request.json_data = json.dumps(constraint)
        self.get_logger().info(f"    Sending: {constraint['name']} ({constraint['type']})")

        try:
            future = service_client.call_async(request)
            rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
            if not future.done():
                self.get_logger().error("      Service call timed out")
                return False
            response = future.result()
        except Exception as e:
            self.get_logger().error(f"      Error: {e}")
            return False

        if response is None:
            self.get_logger().error("      Service call returned None")
            return False
        if not response.success:
            self.get_logger().error(f"      FAILED: {response.message}")
            return False
        self.get_logger().info(f"      SUCCESS: {response.message}")
        return True


def main(args=None):
    rclpy.init(args=args)

    node = CollisionConstraintLoaderNode()

    try:
        # Load constraints synchronously (not in a spin context)
        node.load_constraints()
        node.get_logger().info("Constraint loader finished. Node will exit.")
    except KeyboardInterrupt:
        pass
    except Exception as e:
        node.get_logger().error(f"Error loading constraints: {e}")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
