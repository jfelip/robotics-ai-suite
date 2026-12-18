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

def create_collada_with_axis(path, axis):
    content = f"""<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset>
    <up_axis>{axis}</up_axis>
  </asset>
</COLLADA>
"""
    with open(path, 'w') as f:
        f.write(content)

@patch('psv_core.scene_manager.trimesh')
@patch('psv_core.scene_manager.os.path.exists')
def test_collada_up_axis_y_does_not_apply_extra_rotation(mock_exists, mock_trimesh, visualizer):
    mock_exists.return_value = True
    mock_trimesh.Scene = type('Scene', (object,), {})
    
    mock_mesh = MagicMock()
    mock_mesh.copy.return_value = mock_mesh
    mock_mesh.units = None
    mock_mesh.extents = np.array([1.0, 1.0, 1.0])
    mock_trimesh.load.return_value = mock_mesh
    
    with tempfile.TemporaryDirectory() as tmpdir:
        dae_path = os.path.join(tmpdir, "y_up.dae")
        create_collada_with_axis(dae_path, "Y_UP")
        
        msg = MagicMock()
        msg.name = "link_y"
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
        
        visualizer.update_link(msg)
        
        # trimesh/collada already imports the mesh in its scene frame. Applying
        # another up_axis rotation here double-rotates Y_UP robot meshes.
        mock_mesh.apply_transform.assert_not_called()

@patch('psv_core.scene_manager.trimesh')
@patch('psv_core.scene_manager.os.path.exists')
def test_collada_up_axis_z(mock_exists, mock_trimesh, visualizer):
    mock_exists.return_value = True
    mock_trimesh.Scene = type('Scene', (object,), {})
    
    mock_mesh = MagicMock()
    mock_mesh.copy.return_value = mock_mesh
    mock_mesh.units = None
    mock_mesh.extents = np.array([1.0, 1.0, 1.0])
    mock_trimesh.load.return_value = mock_mesh
    
    with tempfile.TemporaryDirectory() as tmpdir:
        dae_path = os.path.join(tmpdir, "z_up.dae")
        create_collada_with_axis(dae_path, "Z_UP")
        
        msg = MagicMock()
        msg.name = "link_z"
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
        
        visualizer.update_link(msg)
        
        # Verify apply_transform was NOT called (Z_UP is default)
        mock_mesh.apply_transform.assert_not_called()
