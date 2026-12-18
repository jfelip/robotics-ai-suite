# Copyright (c) 2025 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""
Render backend abstraction for physics_sim_view.

This module provides an abstract interface for render engines, similar to how
physics_sim abstracts the physics engine. Supported backends:
- Pyrender: Offscreen OpenGL rendering for camera image generation
- SAPIEN: Vulkan rasterizer (C++) with PBR materials and shadows, for high camera rates
- Viser: Interactive web-based 3D visualization for debugging

Example usage:
    from psv_core.render_backends import create_render_engine
    
    # Create offscreen renderer
    engine = create_render_engine('pyrender')
    engine.add_body('robot', '/path/to/robot.urdf', [0, 0, 0, 0, 0, 0, 1])
    engine.add_camera('cam1', width=640, height=480, fx=525, fy=525, cx=320, cy=240)
    
    # Render images
    color, depth = engine.render_camera('cam1')
"""

from .generic_render_engine import (
    GenericRenderEngine,
    RenderCamera,
    RenderBody,
    RenderEngineCapabilities,
    RenderMode,
    CameraIntrinsics,
    LinkState,
)
from .factory import create_render_engine, get_available_backends, resolve_backend
from .mesh_cache import MeshCache, get_mesh_cache

__all__ = [
    # Core classes
    'GenericRenderEngine',
    'RenderCamera',
    'RenderBody',
    'RenderEngineCapabilities',
    'RenderMode',
    'CameraIntrinsics',
    'LinkState',
    # Factory functions
    'create_render_engine',
    'get_available_backends',
    'resolve_backend',
    # Mesh caching
    'MeshCache',
    'get_mesh_cache',
]
