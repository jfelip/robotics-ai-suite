# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import pytest
import numpy as np
import os
import tempfile
from unittest.mock import MagicMock, patch
from psv_core.scene_manager import ObjectVisualizer

@pytest.fixture
def visualizer():
    server = MagicMock()
    return ObjectVisualizer("test_bot", server)

@patch('psv_core.scene_manager.trimesh')
@patch('psv_core.scene_manager.os.path.exists')
def test_large_collada_autoscale(mock_exists, mock_trimesh, visualizer):
    # Mock exists
    mock_exists.return_value = True
    
    # Mock trimesh.Scene
    mock_trimesh.Scene = type('Scene', (object,), {})

    # Mock mesh
    mock_mesh = MagicMock()
    mock_mesh.copy.return_value = mock_mesh
    mock_mesh.units = None
    # Large extents (e.g. 2000 units)
    mock_mesh.extents = np.array([2000.0, 2000.0, 2000.0])
    
    mock_trimesh.load.return_value = mock_mesh
    
    with tempfile.TemporaryDirectory() as tmpdir:
        # Create a dummy dae file so it's identified as collada
        dae_path = os.path.join(tmpdir, "large.dae")
        with open(dae_path, 'w') as f:
            f.write("<COLLADA></COLLADA>")
            
        # Mock message
        msg = MagicMock()
        msg.name = "link_large"
        msg.mesh_resource = f"file://{dae_path}"
        msg.pose.position.x = 0
        msg.pose.position.y = 0
        msg.pose.position.z = 0
        msg.pose.orientation.w = 1
        msg.pose.orientation.x = 0
        msg.pose.orientation.y = 0
        msg.pose.orientation.z = 0
        msg.scale = None
        # Identity visual offset
        msg.visual_offset.position.x = 0.0
        msg.visual_offset.position.y = 0.0
        msg.visual_offset.position.z = 0.0
        msg.visual_offset.orientation.x = 0.0
        msg.visual_offset.orientation.y = 0.0
        msg.visual_offset.orientation.z = 0.0
        msg.visual_offset.orientation.w = 1.0
        
        # Declared Collada scale is 1.0, so only the size heuristic applies.
        with patch('psv_core.scene_manager.get_collada_scale', return_value=1.0):
            visualizer.update_link(msg)
            
        # Verify apply_scale(0.001) was called
        # Note: apply_scale might be called multiple times if we had other logic, 
        # but here we expect it specifically for the fix.
        mock_mesh.apply_scale.assert_called_with(0.001)

@patch('psv_core.scene_manager.trimesh')
@patch('psv_core.scene_manager.os.path.exists')
def test_normal_collada_no_autoscale(mock_exists, mock_trimesh, visualizer):
    # Mock exists
    mock_exists.return_value = True
    mock_trimesh.Scene = type('Scene', (object,), {})

    # Mock mesh
    mock_mesh = MagicMock()
    mock_mesh.copy.return_value = mock_mesh
    mock_mesh.units = None
    # Normal extents (e.g. 1.0 unit)
    mock_mesh.extents = np.array([1.0, 1.0, 1.0])
    
    mock_trimesh.load.return_value = mock_mesh
    
    with tempfile.TemporaryDirectory() as tmpdir:
        dae_path = os.path.join(tmpdir, "normal.dae")
        with open(dae_path, 'w') as f:
            f.write("<COLLADA></COLLADA>")
            
        msg = MagicMock()
        msg.name = "link_normal"
        msg.mesh_resource = f"file://{dae_path}"
        msg.pose.position.x = 0
        msg.pose.position.y = 0
        msg.pose.position.z = 0
        msg.pose.orientation.w = 1
        msg.pose.orientation.x = 0
        msg.pose.orientation.y = 0
        msg.pose.orientation.z = 0
        msg.scale = None
        msg.visual_offset.position.x = 0.0
        msg.visual_offset.position.y = 0.0
        msg.visual_offset.position.z = 0.0
        msg.visual_offset.orientation.x = 0.0
        msg.visual_offset.orientation.y = 0.0
        msg.visual_offset.orientation.z = 0.0
        msg.visual_offset.orientation.w = 1.0
        
        with patch('psv_core.scene_manager.get_collada_scale', return_value=1.0):
            visualizer.update_link(msg)
            
        # Verify apply_scale was NOT called
        mock_mesh.apply_scale.assert_not_called()
