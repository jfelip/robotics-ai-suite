# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

from typing import List, Dict, Any
from rclpy.node import Node


class DiscoveryService:
    def __init__(self, node: Node):
        self._node = node

    def find_topics_by_type(self, type_name: str) -> List[str]:
        """Find all topics of a specific message type."""
        topic_names_and_types = self._node.get_topic_names_and_types()
        matches = []
        for name, types in topic_names_and_types:
            if type_name in types:
                matches.append(name)
        return matches

    def find_services_by_type(self, type_name: str) -> List[str]:
        """Find all services of a specific service type."""
        service_names_and_types = self._node.get_service_names_and_types()
        matches = []
        for name, types in service_names_and_types:
            if type_name in types:
                matches.append(name)
        return matches

    def discover_resources(self) -> Dict[str, Any]:
        """Auto-discover relevant simulation resources."""
        resources = {
            "robot_description": [],
            "joint_states": [],
            "cameras": [],
            "lidars": [],
            "wrenches": [],
            "constraints": [],
            "simulation_state": [],
            "controller_managers": []
        }

        # Find robot description (usually a string topic or parameter, but here checking topic)
        resources["robot_description"] = self.find_topics_by_type("std_msgs/msg/String")

        # Find joint states
        resources["joint_states"] = self.find_topics_by_type("sensor_msgs/msg/JointState")

        # Find cameras
        resources["cameras"] = self.find_topics_by_type("sensor_msgs/msg/Image")

        # Find lidars (LaserScan and PointCloud2)
        resources["lidars"] = self.find_topics_by_type("sensor_msgs/msg/LaserScan")
        resources["lidars"].extend(self.find_topics_by_type("sensor_msgs/msg/PointCloud2"))

        # Find wrenches
        resources["wrenches"] = self.find_topics_by_type("geometry_msgs/msg/WrenchStamped")

        # Find constraints
        resources["constraints"] = self.find_topics_by_type("policy_execution_guardrails_msgs/msg/ConstraintInfluenceArray")

        # Find simulation state
        resources["simulation_state"] = self.find_topics_by_type(
            "physics_sim_interfaces/msg/SimulationState"
        )

        # Find controller managers
        # We look for the list_controllers service
        cm_services = self.find_services_by_type("controller_manager_msgs/srv/ListControllers")
        # Extract namespace from service name (e.g. /my_robot/controller_manager/list_controllers -> /my_robot)
        # Or just store the service prefix
        resources["controller_managers"] = cm_services

        return resources
