# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import pytest
import os
import tempfile
from unittest.mock import MagicMock, patch
from psv_core.scene_manager import ObjectVisualizer
from psv_core.render_backends.utils import get_collada_scale

@pytest.fixture
def visualizer():
    server = MagicMock()
    return ObjectVisualizer("test_bot", server)

def create_dummy_collada(path, scale):
    content = f"""<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset>
    <unit meter="{scale}" name="meter"/>
    <up_axis>Z_UP</up_axis>
  </asset>
</COLLADA>
"""
    with open(path, 'w') as f:
        f.write(content)

def test_get_collada_scale(visualizer):
    with tempfile.TemporaryDirectory() as tmpdir:
        dae_path = os.path.join(tmpdir, "test.dae")
        
        # Test 0.001
        create_dummy_collada(dae_path, 0.001)
        scale = get_collada_scale(dae_path)
        assert scale == 0.001
        
        # Test 1.0
        create_dummy_collada(dae_path, 1.0)
        scale = get_collada_scale(dae_path)
        assert scale == 1.0
        
        # Test 0.0254 (inches)
        create_dummy_collada(dae_path, 0.0254)
        scale = get_collada_scale(dae_path)
        assert scale == 0.0254

@patch('psv_core.scene_manager.trimesh.load')
def test_update_link_collada_scale(mock_load, visualizer):
    # Mock mesh
    mock_mesh = MagicMock()
    mock_mesh.copy.return_value = mock_mesh
    # Ensure units is None so we rely on collada scale
    mock_mesh.units = None 
    mock_load.return_value = mock_mesh
    
    with tempfile.TemporaryDirectory() as tmpdir:
        dae_path = os.path.join(tmpdir, "test.dae")
        create_dummy_collada(dae_path, 0.001)
        
        # Mock message
        msg = MagicMock()
        msg.name = "link1"
        msg.mesh_resource = f"file://{dae_path}"
        msg.pose.position.x = 0
        msg.pose.position.y = 0
        msg.pose.position.z = 0
        msg.pose.orientation.w = 1
        msg.pose.orientation.x = 0
        msg.pose.orientation.y = 0
        msg.pose.orientation.z = 0
        msg.scale = None
        
        # Set visual offset to identity
        msg.visual_offset.position.x = 0.0
        msg.visual_offset.position.y = 0.0
        msg.visual_offset.position.z = 0.0
        msg.visual_offset.orientation.x = 0.0
        msg.visual_offset.orientation.y = 0.0
        msg.visual_offset.orientation.z = 0.0
        msg.visual_offset.orientation.w = 1.0
        
        visualizer.update_link(msg)
        
        # Verify apply_scale was called with 0.001
        mock_mesh.apply_scale.assert_called_with(0.001)
