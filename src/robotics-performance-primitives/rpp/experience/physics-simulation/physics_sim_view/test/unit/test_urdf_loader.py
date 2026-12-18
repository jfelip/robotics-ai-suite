# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import pytest
from unittest.mock import MagicMock, patch
import numpy as np
from psv_core.urdf_loader import URDFLoader

# Sample URDF string for testing
SAMPLE_URDF = """
<robot name="test_robot">
  <link name="base_link">
    <visual>
      <geometry>
        <box size="1 1 1"/>
      </geometry>
    </visual>
  </link>
  <link name="link1">
    <visual>
      <geometry>
        <cylinder length="0.6" radius="0.2"/>
      </geometry>
    </visual>
  </link>
  <joint name="joint1" type="revolute">
    <parent link="base_link"/>
    <child link="link1"/>
    <origin rpy="0 0 0" xyz="0 0 1"/>
    <axis xyz="0 0 1"/>
    <limit lower="-1.57" upper="1.57" effort="10" velocity="1"/>
  </joint>
</robot>
"""


@pytest.fixture
def mock_viser_server():
    return MagicMock()


def test_urdf_loader_init():
    loader = URDFLoader()
    assert loader is not None


def test_load_urdf_string():
    loader = URDFLoader()
    # We mock the internal parsing if it relies on external libraries that might fail or be complex
    # But urdf_parser_py should be pure python.
    # However, since we haven't implemented it, this test expects the method to exist.

    with patch("urdf_parser_py.urdf.URDF.from_xml_string") as mock_parse:
        mock_robot = MagicMock()
        mock_parse.return_value = mock_robot

        robot_model = loader.load(SAMPLE_URDF)
        assert robot_model == mock_robot
        mock_parse.assert_called_once_with(SAMPLE_URDF)


def test_get_link_visuals():
    loader = URDFLoader()
    # Setup a mock robot model
    mock_robot = MagicMock()
    mock_link = MagicMock()
    mock_link.name = "base_link"
    mock_visual = MagicMock()
    # Configure origin mock to have valid xyz/rpy
    mock_origin = MagicMock()
    mock_origin.xyz = [0.0, 0.0, 0.0]
    mock_origin.rpy = [0.0, 0.0, 0.0]
    mock_visual.origin = mock_origin

    mock_link.visual = mock_visual
    mock_robot.link_map = {"base_link": mock_link}

    loader.robot_model = mock_robot

    visuals = loader.get_link_visuals("base_link")
    # This depends on implementation details, but let's assume it returns a list of visuals
    # For now, just checking it runs
    assert visuals is not None
