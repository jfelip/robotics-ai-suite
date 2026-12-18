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
@patch('psv_core.scene_manager.os.path.exists')
def test_debug_frames_toggle(mock_exists, mock_trimesh, visualizer):
    # Mock exists
    mock_exists.return_value = True
    mock_trimesh.Scene = type('Scene', (object,), {})
    
    # Mock mesh
    mock_mesh = MagicMock()
    mock_mesh.copy.return_value = mock_mesh
    mock_mesh.units = None
    mock_trimesh.load.return_value = mock_mesh

    # Mock server scene
    visualizer.server.scene.add_frame = MagicMock()
    visualizer.server.scene.add_mesh_trimesh = MagicMock()
    visualizer.server.scene.add_line_segments = MagicMock()
    
    # Create a link with offset
    msg = MagicMock()
    msg.name = "link1"
    msg.mesh_resource = "file://dummy.stl"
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
    
    # Update link (should store offset)
    visualizer.update_link(msg)
    
    # Reset mock because update_link might add a frame if no mesh
    visualizer.server.scene.add_frame.reset_mock()
    
    # Enable frames
    visualizer.set_frame_visibility(True)
    
    # Verify frames added
    assert visualizer.server.scene.add_frame.call_count == 1
    assert visualizer.server.scene.add_line_segments.call_count == 1
    
    # Check calls
    calls_frame = visualizer.server.scene.add_frame.call_args_list
    # Ref frame
    assert calls_frame[0][0][0].endswith("/ref_frame")
    
    calls_lines = visualizer.server.scene.add_line_segments.call_args_list
    # Visual frame
    assert calls_lines[0][0][0].endswith("/visual_frame")
    
    # Mock handles for removal
    mock_handle_ref = MagicMock()
    mock_handle_vis = MagicMock()
    visualizer.frame_handles["link1"] = {'ref': mock_handle_ref, 'visual': mock_handle_vis}
    
    # Disable frames
    visualizer.set_frame_visibility(False)
    
    # Verify removal
    mock_handle_ref.remove.assert_called_once()
    mock_handle_vis.remove.assert_called_once()
    assert "link1" not in visualizer.frame_handles
