# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import pytest
from unittest.mock import MagicMock
from psv_core.discovery import DiscoveryService


@pytest.fixture
def mock_node():
    node = MagicMock()
    node.get_topic_names_and_types.return_value = [
        ("/robot_description", ["std_msgs/msg/String"]),
        ("/joint_states", ["sensor_msgs/msg/JointState"]),
        ("/camera/image_raw", ["sensor_msgs/msg/Image"]),
        ("/physics_sim/simulation_state", ["physics_sim_interfaces/msg/SimulationState"]),
    ]
    return node


def test_discovery_init(mock_node):
    discovery = DiscoveryService(mock_node)
    assert discovery is not None


def test_find_robot_description(mock_node):
    discovery = DiscoveryService(mock_node)
    topics = discovery.find_topics_by_type("std_msgs/msg/String")
    assert "/robot_description" in topics


def test_auto_discover(mock_node):
    discovery = DiscoveryService(mock_node)
    resources = discovery.discover_resources()

    assert "robot_description" in resources
    assert "joint_states" in resources
    assert "cameras" in resources
    assert "/camera/image_raw" in resources["cameras"]
    assert resources["simulation_state"] == ["/physics_sim/simulation_state"]
