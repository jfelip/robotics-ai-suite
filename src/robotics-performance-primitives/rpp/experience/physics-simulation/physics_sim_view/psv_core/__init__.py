# Copyright (c) 2025 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""
Physics Sim View Core (psv_core)

Provides visualization and rendering components for physics simulation:
- Render backends (pyrender, sapien) with abstract interface
- ROS2 node for camera image generation
- Interactive SAPIEN simulator viewer
"""

from .render_backends import (
    GenericRenderEngine,
    RenderCamera,
    RenderBody,
    RenderEngineCapabilities,
    create_render_engine,
    get_available_backends,
)

__all__ = [
    'GenericRenderEngine',
    'RenderCamera',
    'RenderBody',
    'RenderEngineCapabilities',
    'create_render_engine',
    'get_available_backends',
]
