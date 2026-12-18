# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import pytest
from unittest.mock import MagicMock
from psv_core.scene_manager import SceneManager

# Mock message classes
class MockPose:
    def __init__(self):
        self.position = MagicMock(x=0, y=0, z=0)
        self.orientation = MagicMock(x=0, y=0, z=0, w=1)

class MockLink:
    def __init__(self, name):
        self.name = name
        self.mesh_resource = ""
        self.pose = MockPose()
        self.scale = MagicMock(x=1, y=1, z=1)

class MockObject:
    def __init__(self, name):
        self.name = name
        self.urdf_path = ""
        self.links = []

class MockState:
    def __init__(self):
        self.objects = []
        self.contacts = []

@pytest.fixture
def scene_manager():
    mock_server = MagicMock()
    return SceneManager(mock_server)

def test_update_simulation_state(scene_manager):
    state = MockState()
    obj = MockObject("test_obj")
    link = MockLink("link1")
    obj.links.append(link)
    state.objects.append(obj)

    scene_manager.update_simulation_state(state)

    assert "test_obj" in scene_manager.objects
    assert "link1" in scene_manager.objects["test_obj"].links

def test_add_robot_model(scene_manager):
    mock_model = MagicMock()
    scene_manager.add_robot_model("test_robot", mock_model)
    assert "test_robot" in scene_manager.robot_models
