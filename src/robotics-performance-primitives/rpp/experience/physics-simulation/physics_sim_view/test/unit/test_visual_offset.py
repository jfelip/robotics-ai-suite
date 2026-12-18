# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import pytest
import numpy as np
from unittest.mock import MagicMock, patch
from psv_core.scene_manager import ObjectVisualizer

@pytest.fixture
def visualizer():
    server = MagicMock()
    return ObjectVisualizer("test_bot", server)

@patch('psv_core.scene_manager.trimesh')
@patch('psv_core.scene_manager.Rotation')
@patch('psv_core.scene_manager.os.path.exists')
def test_update_link_visual_offset(mock_exists, mock_rotation, mock_trimesh, visualizer):
    # Mock exists
    mock_exists.return_value = True
    
    # Mock trimesh.Scene to be a type so isinstance works
    mock_trimesh.Scene = type('Scene', (object,), {})

    # Mock mesh
    mock_mesh = MagicMock()
    mock_mesh.copy.return_value = mock_mesh
    mock_mesh.units = None
    mock_trimesh.load.return_value = mock_mesh
    
    # Mock Rotation
    mock_R = MagicMock()
    mock_R.as_matrix.return_value = np.eye(3)
    mock_rotation.from_quat.return_value = mock_R

    # Mock message with visual offset
    msg = MagicMock()
    msg.name = "link1"
    msg.mesh_resource = "file://test.stl"
    msg.pose.position.x = 0
    msg.pose.position.y = 0
    msg.pose.position.z = 0
    msg.pose.orientation.w = 1
    msg.pose.orientation.x = 0
    msg.pose.orientation.y = 0
    msg.pose.orientation.z = 0
    msg.scale = None
    
    # Set visual offset
    msg.visual_offset.position.x = 1.0
    msg.visual_offset.position.y = 0.0
    msg.visual_offset.position.z = 0.0
    msg.visual_offset.orientation.x = 0.0
    msg.visual_offset.orientation.y = 0.0
    msg.visual_offset.orientation.z = 0.0
    msg.visual_offset.orientation.w = 1.0
    
    # We need to ensure hasattr(msg, 'visual_offset') is True, which it is for MagicMock by default if we access it.
    # But we need to make sure the values are set.
    
    visualizer.update_link(msg)
    
    # Verify apply_transform was called
    assert mock_mesh.apply_transform.called
    
    # Verify Rotation.from_quat was called with correct quat
    (quat,), _ = mock_rotation.from_quat.call_args
    np.testing.assert_allclose(quat, [0.0, 0.0, 0.0, 1.0])

@patch('psv_core.scene_manager.trimesh')
@patch('psv_core.scene_manager.os.path.exists')
def test_update_link_no_visual_offset(mock_exists, mock_trimesh, visualizer):
    # Mock exists
    mock_exists.return_value = True
    
    # Mock trimesh.Scene
    mock_trimesh.Scene = type('Scene', (object,), {})

    # Mock mesh
    mock_mesh = MagicMock()
    mock_mesh.copy.return_value = mock_mesh
    mock_mesh.units = None
    mock_trimesh.load.return_value = mock_mesh
    
    # Mock message without visual offset (identity)
    msg = MagicMock()
    msg.name = "link1"
    msg.mesh_resource = "file://test.stl"
    msg.pose.position.x = 0
    msg.pose.position.y = 0
    msg.pose.position.z = 0
    msg.pose.orientation.w = 1
    msg.pose.orientation.x = 0
    msg.pose.orientation.y = 0
    msg.pose.orientation.z = 0
    msg.scale = None
    
    # Set identity offset
    msg.visual_offset.position.x = 0.0
    msg.visual_offset.position.y = 0.0
    msg.visual_offset.position.z = 0.0
    msg.visual_offset.orientation.x = 0.0
    msg.visual_offset.orientation.y = 0.0
    msg.visual_offset.orientation.z = 0.0
    msg.visual_offset.orientation.w = 1.0
    
    visualizer.update_link(msg)
    
    # Verify apply_transform was NOT called (optimization)
    assert not mock_mesh.apply_transform.called
