# Copyright (c) 2025 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""
Pyrender-based render engine backend for offscreen camera image generation.

This backend uses pyrender with EGL or OSMesa for headless rendering, making it
suitable for simulating camera sensors in robotics applications.

Features:
- Automatic headless backend detection (EGL preferred, OSMesa fallback)
- URDF mesh loading with Collada fixes
- Pinhole camera model with ROS-compatible intrinsics
- RGB and depth image output
- Support for primitive shapes (box, sphere, cylinder, capsule)
"""

import os
import numpy as np
from typing import Dict, List, Optional, Tuple, Any
from dataclasses import dataclass, field

# ---------------------------------------------------------------------------
# glibc malloc tuning — prevent heap fragmentation from large transient
# buffers (glReadPixels bytes, np.tobytes for ROS messages).
#
# By default glibc's mmap threshold is *dynamic*: it starts at 128 KB but
# ratchets upward every time an mmap-allocated chunk is freed, up to 32 MB.
# This means that after a few frames the threshold can exceed the size of
# our per-frame allocations (~0.6–1.2 MB), causing them to fall back to
# sbrk.  sbrk memory can only be returned to the OS if ALL memory above
# the break point is freed — with interleaved allocations this never
# happens, so RSS grows monotonically.
#
# Fixing the threshold via mallopt() disables the dynamic ratchet and
# ensures every allocation >= the threshold uses mmap.  Each mmap region
# is returned to the OS immediately on free via munmap, keeping RSS stable.
# ---------------------------------------------------------------------------
try:
    import ctypes as _ctypes_init
    _libc_init = _ctypes_init.CDLL('libc.so.6')
    _libc_init.mallopt(-3, 65536)   # M_MMAP_THRESHOLD: 64 KB (default: 128 KB dynamic)
    _libc_init.mallopt(-1, 65536)   # M_TRIM_THRESHOLD: 64 KB (default: 128 KB)
    _libc_init.mallopt(-4, 65536)   # M_MMAP_MAX: allow many concurrent mmap regions
    del _ctypes_init, _libc_init
except Exception:
    pass

from .generic_render_engine import (
    GenericRenderEngine,
    RenderCamera,
    RenderBody,
    RenderEngineCapabilities,
    RenderMode,
    CameraIntrinsics,
    LinkState,
)
from .utils import (
    resolve_package_path,
    load_mesh,
    load_mesh_with_textures,
    create_primitive_mesh,
    is_primitive_mesh,
    parse_primitive_type,
    pose_to_matrix,
    setup_headless_rendering,
)

# ---------------------------------------------------------------------------
# Headless rendering setup — DEFERRED
# ---------------------------------------------------------------------------
# PyOpenGL locks its platform (EGL / OSMesa / pyglet) on first import of
# pyrender.  In ROS workspaces this module may be imported at kernel
# startup (via colcon's PYTHONPATH) BEFORE the user's notebook cell has
# a chance to call setup_headless_rendering().  To avoid locking the
# wrong platform we defer the `import pyrender` until start() is called.
# At that point PYOPENGL_PLATFORM should already be set correctly.
_headless_backend: Optional[str] = None  # set in _ensure_pyrender()

# Lazy-imported globals — populated by _ensure_pyrender()
pyrender = None
trimesh = None
cv2 = None
HAS_PYRENDER: bool = False

try:
    from urdf_parser_py.urdf import URDF
    HAS_URDF_PARSER = True
except ImportError:
    HAS_URDF_PARSER = False
    URDF = None


def _purge_opengl_modules() -> None:
    """Remove all OpenGL / pyrender modules from ``sys.modules``.

    PyOpenGL locks its platform (EGL, OSMesa, pyglet …) on first import
    and never re-reads ``PYOPENGL_PLATFORM`` afterwards.  In Jupyter
    notebooks the kernel's autocomplete subsystem (jedi) may import
    pyrender/OpenGL before the user's code has a chance to configure the
    headless backend.  Purging the cached modules and re-importing lets
    PyOpenGL pick up the correct ``PYOPENGL_PLATFORM`` value.
    """
    import sys as _sys
    stale = [k for k in _sys.modules
             if k == 'pyrender' or k.startswith('pyrender.')
             or k == 'OpenGL' or k.startswith('OpenGL.')]
    for k in stale:
        del _sys.modules[k]


def _ensure_pyrender() -> bool:
    """Lazy-import pyrender after PYOPENGL_PLATFORM is configured.

    Handles the common scenario where the Jupyter kernel's autocomplete
    (jedi) pre-imports pyrender/OpenGL and locks the wrong platform
    before the user's notebook cell can call ``setup_headless_rendering``.
    When a platform mismatch is detected the stale modules are purged
    and pyrender is re-imported with the correct backend.
    """
    global pyrender, trimesh, cv2, HAS_PYRENDER, _headless_backend

    desired = os.environ.get('PYOPENGL_PLATFORM', '')

    if HAS_PYRENDER:
        if not desired:
            return True
        # Check whether the loaded platform matches the env var.
        try:
            from OpenGL import platform as _ogl_plat
            plat_name = type(_ogl_plat.PLATFORM).__name__.lower()
            if desired.lower() in plat_name:
                return True
            # Platform mismatch — reset and fall through to re-import.
            HAS_PYRENDER = False
        except Exception:
            return True

    # If PYOPENGL_PLATFORM is already explicitly set (e.g. by the
    # notebook's cell 3 calling setup_headless_rendering()), honour that
    # value instead of re-running detection which might pick a different
    # backend.
    if desired:
        _headless_backend = desired
    else:
        # No explicit platform set — run detection.
        _headless_backend = setup_headless_rendering()

    # Purge any stale OpenGL / pyrender modules so PyOpenGL re-reads
    # PYOPENGL_PLATFORM and selects the correct platform.
    _purge_opengl_modules()

    try:
        import pyrender as _pyrender
        import trimesh as _trimesh
        import cv2 as _cv2
        pyrender = _pyrender
        trimesh = _trimesh
        cv2 = _cv2
        HAS_PYRENDER = True
        return True
    except ImportError:
        return False


@dataclass
class PyrenderLinkNode:
    """Tracks pyrender nodes for a link."""
    frame_node: Any  # pyrender.Node for the link frame
    visual_node: Optional[Any] = None  # pyrender.Node for the visual mesh
    visual_offset: np.ndarray = field(default_factory=lambda: np.eye(4))


class RenderEnginePyrender(GenericRenderEngine):
    """
    Pyrender-based offscreen render engine.
    
    This implementation provides high-quality offscreen rendering using
    pyrender's OpenGL backend. It automatically configures EGL or OSMesa
    for headless operation in containerized environments.
    
    Synchronized Rendering:
        Rendering is triggered explicitly via render_camera() calls.
        For deterministic results with physics simulation, call render_camera()
        after each SimulationState update.
    
    Example:
        engine = RenderEnginePyrender()
        engine.start()
        
        # Add scene content
        engine.add_body('robot', '/path/to/robot.urdf')
        engine.add_camera('cam1', 'camera_frame', 
                          CameraIntrinsics(640, 480, 525, 525, 320, 240))
        
        # Update poses from simulation
        engine.update_link_poses('robot', link_states)
        engine.update_camera_pose('cam1', camera_pose_matrix)
        
        # Render
        color, depth = engine.render_camera('cam1')
    """
    
    def __init__(self, mode: RenderMode = RenderMode.OFFSCREEN):
        """
        Initialize the Pyrender render engine.
        
        Args:
            mode: Render mode (only OFFSCREEN is fully supported)
        """
        super().__init__(mode)
        
        # Try to ensure pyrender is available (may be deferred until start())
        if not HAS_PYRENDER and not _ensure_pyrender():
            raise ImportError("pyrender is required for RenderEnginePyrender. "
                            "Install with: pip install pyrender")
        
        self._scene: Optional[pyrender.Scene] = None
        self._body_nodes: Dict[str, Dict[str, PyrenderLinkNode]] = {}
        self._camera_nodes: Dict[str, pyrender.Node] = {}
        # Shared renderer, sized to the largest camera. Cameras of smaller size render with
        # scaled intrinsics and are resized to their native size.
        self._renderer: Optional[pyrender.OffscreenRenderer] = None
        self._renderer_size: Tuple[int, int] = (0, 0)  # Current renderer viewport size
        self._render_scale: Dict[str, float] = {}  # Intrinsics scale applied to each camera node
        self._urdf_cache: Dict[str, Any] = {}
        self._headless_backend = _headless_backend
        
        # GPU/OpenGL info (populated on first render)
        self._gpu_info: Optional[Dict[str, str]] = None
        
        # --- Renderer recycling (Mesa/llvmpipe memory leak mitigation) ---
        # Mesa 23.2.1 llvmpipe+LLVM-15 leaks ~185 MB of C-level heap memory
        # per render cycle (gallivm JIT metadata, lp_scene data blocks,
        # pipe_transfer staging buffers).  These allocations are inside
        # Mesa's C code and cannot be freed from Python.  The only way to
        # reclaim them is to destroy the entire OpenGL context, which
        # forces Mesa to tear down all internal state.  We therefore
        # periodically destroy and recreate the OffscreenRenderer.
        # The new context requires all mesh VAOs/VBOs to be re-uploaded
        # (pyrender's Renderer._update_context handles this automatically
        # because its _meshes set is empty after recreation).
        #
        # NOTE: Recycling is DISABLED when using EGL with hardware GPU
        # drivers (e.g. NVIDIA).  The memory leak is specific to
        # Mesa/llvmpipe; hardware drivers manage memory correctly.
        # Repeatedly destroying and recreating EGL contexts on NVIDIA
        # causes GPU pipeline stalls that freeze other OpenGL/WebGL
        # clients (e.g. the viser viewer's browser).
        self._render_cycle_count: int = 0
        self._renderer_recycle_interval: int = 10  # recycle every N render calls (0 = disabled)
        
        # Pre-allocated output buffers per camera — avoids heap fragmentation
        # from pyrender's glReadPixels which creates new large byte buffers
        # every frame.  Without this, glibc malloc fragments the heap and
        # RSS grows ~3 MB/frame because the freed pages are never returned
        # to the OS (mmap threshold not reached for most allocations).
        self._color_buf: Dict[str, np.ndarray] = {}  # cam_name -> (H,W,3) uint8
        self._depth_buf: Dict[str, np.ndarray] = {}  # cam_name -> (H,W) float32
        
        # Fine-grained profiling (times in ms, reset each telemetry interval)
        self._profiling: Dict[str, List[float]] = {
            'set_main_camera': [],
            'renderer_create': [],
            'render_call': [],
            'color_copy': [],
            'depth_copy': [],
        }
        
        # Lighting
        self._ambient_light = [0.15, 0.15, 0.18]  # Subtle cool ambient
        self._directional_lights: List[pyrender.Node] = []
    
    def _look_at_rotation(self, eye: List[float], target: List[float]) -> np.ndarray:
        """
        Compute rotation matrix for light looking from eye toward target.
        
        Returns 3x3 rotation matrix.
        """
        eye = np.array(eye, dtype=np.float64)
        target = np.array(target, dtype=np.float64)
        
        # Direction vector (light points toward target)
        forward = target - eye
        forward = forward / (np.linalg.norm(forward) + 1e-8)
        
        # Choose up vector (prefer world Z)
        world_up = np.array([0, 0, 1], dtype=np.float64)
        if abs(np.dot(forward, world_up)) > 0.99:
            world_up = np.array([0, 1, 0], dtype=np.float64)
        
        # Compute right and up
        right = np.cross(forward, world_up)
        right = right / (np.linalg.norm(right) + 1e-8)
        up = np.cross(right, forward)
        up = up / (np.linalg.norm(up) + 1e-8)
        
        # Build rotation matrix (columns are right, up, -forward for OpenGL convention)
        rotation = np.eye(3)
        rotation[:, 0] = right
        rotation[:, 1] = up
        rotation[:, 2] = -forward  # OpenGL looks down -Z
        
        return rotation
    
    def get_capabilities(self) -> RenderEngineCapabilities:
        """Get Pyrender backend capabilities."""
        return RenderEngineCapabilities(
            supports_offscreen=True,
            supports_interactive=False,  # Pyrender doesn't have interactive viewer
            supports_shadows=False,  # Pyrender doesn't support shadows well
            supports_semantic_segmentation=True,  # Via node flags
            supports_instance_segmentation=True,
            supports_depth=True,
            supports_normals=False,
            max_texture_size=4096,
            headless_backend=self._headless_backend,
        )
    
    def get_gpu_info(self) -> Dict[str, str]:
        """
        Get GPU and OpenGL information.
        
        Returns dict with keys: vendor, renderer, version, glsl_version, backend
        """
        if self._gpu_info is not None:
            return self._gpu_info
        
        # Need to query OpenGL context - requires renderer to be created
        info = {
            'vendor': 'Unknown',
            'renderer': 'Unknown', 
            'version': 'Unknown',
            'glsl_version': 'Unknown',
            'backend': self._headless_backend or 'Unknown',
        }
        
        try:
            # Create temporary renderer to query OpenGL
            if self._renderer is None:
                temp_renderer = pyrender.OffscreenRenderer(viewport_width=64, viewport_height=64)
            else:
                temp_renderer = self._renderer
            
            # Query OpenGL info
            from OpenGL import GL
            info['vendor'] = GL.glGetString(GL.GL_VENDOR).decode('utf-8') if GL.glGetString(GL.GL_VENDOR) else 'Unknown'
            info['renderer'] = GL.glGetString(GL.GL_RENDERER).decode('utf-8') if GL.glGetString(GL.GL_RENDERER) else 'Unknown'
            info['version'] = GL.glGetString(GL.GL_VERSION).decode('utf-8') if GL.glGetString(GL.GL_VERSION) else 'Unknown'
            info['glsl_version'] = GL.glGetString(GL.GL_SHADING_LANGUAGE_VERSION).decode('utf-8') if GL.glGetString(GL.GL_SHADING_LANGUAGE_VERSION) else 'Unknown'
            
            # Clean up temp renderer if we created one
            if self._renderer is None:
                temp_renderer.delete()
                
        except Exception as e:
            info['error'] = str(e)
        
        self._gpu_info = info
        return info
    
    def get_profiling_stats(self) -> Dict[str, Dict[str, float]]:
        """
        Get fine-grained profiling statistics.
        
        Returns dict mapping stat name to {mean, std, min, max, count}.
        """
        import statistics
        result = {}
        for name, samples in self._profiling.items():
            if samples:
                result[name] = {
                    'mean': statistics.mean(samples),
                    'std': statistics.stdev(samples) if len(samples) > 1 else 0.0,
                    'min': min(samples),
                    'max': max(samples),
                    'count': len(samples),
                }
            else:
                result[name] = {'mean': 0, 'std': 0, 'min': 0, 'max': 0, 'count': 0}
        return result
    
    def reset_profiling(self):
        """Reset profiling statistics."""
        for samples in self._profiling.values():
            samples.clear()
    
    def start(self) -> bool:
        """
        Start the Pyrender render engine.
        
        Initializes the scene and default lighting.
        
        Returns:
            True if successfully started.
        """
        if self._is_running:
            return True
        
        # Lazy-import pyrender (deferred so PYOPENGL_PLATFORM is set first)
        if not _ensure_pyrender():
            print("[RenderEnginePyrender] Failed to start: pyrender not available")
            return False
        
        # Update instance-level backend (may have changed after platform fix)
        self._headless_backend = _headless_backend
        
        try:
            # Create scene with good ambient lighting (compensates for fewer lights)
            self._scene = pyrender.Scene(
                ambient_light=[0.25, 0.25, 0.28],  # Slightly higher ambient for fewer lights
                bg_color=[0.85, 0.88, 0.92, 1.0],  # Soft sky-like background
            )
            
            # Optimized 2-light setup (good quality, fast rendering):
            # Using fewer lights significantly improves FPS
            
            # 1. Key light - main illumination (warm, bright, from upper-right-front)
            key_light = pyrender.DirectionalLight(color=[1.0, 0.98, 0.95], intensity=4.0)
            key_pose = np.eye(4)
            key_pose[:3, :3] = self._look_at_rotation([2.0, 1.5, 4.0], [0, 0, 0])
            key_pose[:3, 3] = [2.0, 1.5, 4.0]
            key_node = self._scene.add(key_light, pose=key_pose)
            self._directional_lights.append(key_node)
            
            # 2. Fill light - soften shadows, add depth (cool, from left-back)
            fill_light = pyrender.DirectionalLight(color=[0.85, 0.9, 1.0], intensity=2.5)
            fill_pose = np.eye(4)
            fill_pose[:3, :3] = self._look_at_rotation([-1.5, -1.0, 2.5], [0, 0, 0])
            fill_pose[:3, 3] = [-1.5, -1.0, 2.5]
            fill_node = self._scene.add(fill_light, pose=fill_pose)
            self._directional_lights.append(fill_node)
            
            self._is_running = True
            
            # Disable renderer recycling for hardware-accelerated backends.
            # The recycle workaround is only needed for Mesa/llvmpipe which
            # leaks C-heap memory.  On hardware GPU drivers (NVIDIA EGL),
            # context destruction/recreation stalls the GPU pipeline and
            # freezes co-resident WebGL clients such as the viser viewer.
            if self._headless_backend == 'egl':
                gpu_info = self.get_gpu_info()
                gl_renderer = gpu_info.get('renderer', '').lower()
                # Hardware Mesa drivers report "Mesa Intel(R) ...", so "mesa" alone is not software.
                is_software = any(sw in gl_renderer
                                  for sw in ('llvmpipe', 'softpipe', 'swrast'))
                if not is_software:
                    self._renderer_recycle_interval = 0  # disable recycling
                    print(f"[RenderEnginePyrender] Hardware GPU detected "
                          f"({gpu_info.get('renderer', '?')}), "
                          f"renderer recycling DISABLED")
                else:
                    print(f"[RenderEnginePyrender] Software renderer "
                          f"({gpu_info.get('renderer', '?')}), "
                          f"recycling every {self._renderer_recycle_interval} frames")
            
            print(f"[RenderEnginePyrender] Started with backend: {self._headless_backend}")
            return True
            
        except Exception as e:
            print(f"[RenderEnginePyrender] Failed to start: {e}")
            return False
    
    def stop(self) -> None:
        """Stop the render engine and release resources."""
        if not self._is_running:
            return
        
        # Clean up shared renderer
        if self._renderer is not None:
            try:
                self._renderer.delete()
            except Exception:
                pass
            self._renderer = None
            self._renderer_size = (0, 0)
        
        # Clear scene
        self._scene = None
        self._body_nodes.clear()
        self._camera_nodes.clear()
        self._urdf_cache.clear()
        self._directional_lights.clear()
        
        self._is_running = False
        print("[RenderEnginePyrender] Stopped")
    
    def add_body(
        self,
        name: str,
        urdf_path: str,
        position: Tuple[float, float, float] = (0, 0, 0),
        orientation: Tuple[float, float, float, float] = (0, 0, 0, 1),
    ) -> bool:
        """
        Add a body to the scene.
        
        Creates an empty body container. Meshes will be loaded dynamically
        from link state mesh_resource fields in update_link_poses().
        The urdf_path parameter is kept for interface compatibility but
        is not used for loading - meshes come directly from SimulationState.
        """
        if not self._is_running:
            print("[RenderEnginePyrender] Engine not started")
            return False
        
        if name in self._bodies:
            print(f"[RenderEnginePyrender] Body '{name}' already exists")
            return False
        
        # Create empty body container - meshes loaded dynamically from link states
        self._bodies[name] = RenderBody(name=name, urdf_path=urdf_path or "")
        self._body_nodes[name] = {}
        print(f"[RenderEnginePyrender] Registered body '{name}' (meshes loaded from state)")
        return True
    
    def remove_body(self, name: str) -> bool:
        """Remove a body from the scene."""
        if name not in self._bodies:
            return False
        
        # Remove all nodes for this body
        if name in self._body_nodes:
            for link_name, link_node in self._body_nodes[name].items():
                try:
                    self._scene.remove_node(link_node.frame_node)
                except Exception:
                    pass
            del self._body_nodes[name]
        
        # Remove from caches
        if name in self._urdf_cache:
            del self._urdf_cache[name]
        del self._bodies[name]
        
        return True
    
    def update_link_poses(
        self,
        body_name: str,
        link_states: List[LinkState],
    ) -> None:
        """
        Update link poses from SimulationState.
        
        This is the primary method for updating the scene. It processes
        LinkState objects and updates the corresponding pyrender nodes.
        """
        if body_name not in self._body_nodes:
            # Body doesn't exist yet - might need to add it
            return
        
        body_links = self._body_nodes[body_name]
        
        for link_state in link_states:
            link_name = link_state.name
            
            # Check if we need to create this link (mesh might be in message)
            if link_name not in body_links:
                # Create link on-the-fly from mesh_resource
                if link_state.mesh_resource:
                    self._create_link_from_state(body_name, link_state)
            
            if link_name not in body_links:
                continue
            
            # Update pose
            pose_matrix = pose_to_matrix(link_state.position, link_state.orientation)
            link_node = body_links[link_name]
            
            try:
                self._scene.set_pose(link_node.frame_node, pose_matrix)
            except Exception as e:
                print(f"[RenderEnginePyrender] Failed to update pose for {body_name}/{link_name}: {e}")
    
    def _create_link_from_state(self, body_name: str, link_state: LinkState) -> bool:
        """Create a link visualization from a LinkState message."""
        if body_name not in self._body_nodes:
            self._body_nodes[body_name] = {}
        
        mesh_info = ""
        
        # -- Mesh loading -------------------------------------------------
        mesh_list = None  # List[trimesh.Trimesh] or None

        if is_primitive_mesh(link_state.mesh_resource):
            prim_type, _ = parse_primitive_type(link_state.mesh_resource)
            prim = create_primitive_mesh(prim_type, link_state.scale)
            if prim is not None:
                mesh_list = [prim]
                mesh_info = f"primitive:{prim_type} | {prim.vertices.shape[0]} verts, {prim.faces.shape[0]} faces"
                print(f"[RenderEnginePyrender] + {body_name}/{link_state.name}: {mesh_info}")
        else:
            mesh_path = resolve_package_path(link_state.mesh_resource)
            if mesh_path and os.path.exists(mesh_path):
                file_size = os.path.getsize(mesh_path)
                if file_size > 1024 * 1024:
                    size_str = f"{file_size / (1024*1024):.1f} MB"
                elif file_size > 1024:
                    size_str = f"{file_size / 1024:.1f} KB"
                else:
                    size_str = f"{file_size} B"

                # Use texture-preserving loader so pyrender can render
                # UV-mapped textures (diffuse maps, PBR base-color, etc.)
                mesh_list = load_mesh_with_textures(mesh_path, cache=self._mesh_cache)
                if mesh_list:
                    total_v = sum(m.vertices.shape[0] for m in mesh_list)
                    total_f = sum(m.faces.shape[0] for m in mesh_list)
                    n_sub = len(mesh_list)
                    tex_tag = "textured" if n_sub > 1 or (hasattr(mesh_list[0].visual, 'kind') and mesh_list[0].visual.kind == 'texture') else "flat"
                    mesh_info = f"{os.path.basename(mesh_path)} | {size_str} | {total_v} verts, {total_f} faces, {n_sub} sub-mesh(es) [{tex_tag}]"
                    print(f"[RenderEnginePyrender] + {body_name}/{link_state.name}: {mesh_info}")
                else:
                    print(f"[RenderEnginePyrender] Failed to load mesh: {mesh_path}")
            elif mesh_path:
                print(f"[RenderEnginePyrender] Mesh file not found: '{mesh_path}' for {body_name}/{link_state.name}")
            elif link_state.mesh_resource:
                print(f"[RenderEnginePyrender] Could not resolve mesh path: '{link_state.mesh_resource}' for {body_name}/{link_state.name}")

        if not mesh_list:
            return False

        # Calculate visual offset
        visual_offset = pose_to_matrix(
            link_state.visual_offset_position,
            link_state.visual_offset_orientation,
        )

        # Create parent frame node for this link
        link_frame_node = pyrender.Node(name=f"{body_name}/{link_state.name}")
        self._scene.add_node(link_frame_node)

        # Default material for meshes that have no visual data at all
        default_material = pyrender.MetallicRoughnessMaterial(
            baseColorFactor=[0.7, 0.72, 0.75, 1.0],
            metallicFactor=0.3,
            roughnessFactor=0.6,
            alphaMode='OPAQUE',
        )
        material_color = getattr(link_state, 'material_color', None)
        shape_material = None
        if material_color is not None:
            shape_material = pyrender.MetallicRoughnessMaterial(
                baseColorFactor=list(material_color),
                metallicFactor=0.0,
                roughnessFactor=0.55,
                alphaMode='BLEND' if material_color[3] < 1.0 else 'OPAQUE',
            )

        # Build pyrender primitives for each sub-mesh.  For textured
        # meshes pyrender.Mesh.from_trimesh() extracts UV coords and
        # texture images automatically — no manual baking needed.
        pr_primitives = []
        for sub in mesh_list:
            sub_copy = sub.copy()
            sub_copy.apply_scale(link_state.scale)

            has_visual = (
                (hasattr(sub_copy.visual, 'vertex_colors') and
                 sub_copy.visual.vertex_colors is not None and
                 len(sub_copy.visual.vertex_colors) > 0) or
                (hasattr(sub_copy.visual, 'kind') and sub_copy.visual.kind == 'texture') or
                (hasattr(sub_copy.visual, 'material') and sub_copy.visual.material is not None)
            )
            has_texture = hasattr(sub_copy.visual, 'kind') and sub_copy.visual.kind == 'texture'

            if shape_material is not None and not has_texture:
                pr_sub = pyrender.Mesh.from_trimesh(sub_copy, smooth=True, material=shape_material)
            elif has_visual:
                pr_sub = pyrender.Mesh.from_trimesh(sub_copy, smooth=True)
            else:
                pr_sub = pyrender.Mesh.from_trimesh(sub_copy, smooth=True, material=default_material)
            pr_primitives.extend(pr_sub.primitives)

        pr_mesh = pyrender.Mesh(primitives=pr_primitives)

        visual_node = pyrender.Node(
            name=f"{body_name}/{link_state.name}/visual",
            mesh=pr_mesh,
            matrix=visual_offset,
        )
        self._scene.add_node(visual_node, parent_node=link_frame_node)
        
        self._body_nodes[body_name][link_state.name] = PyrenderLinkNode(
            frame_node=link_frame_node,
            visual_node=visual_node,
            visual_offset=visual_offset,
        )
        
        return True
    
    def add_camera(
        self,
        name: str,
        frame_id: str,
        intrinsics: CameraIntrinsics,
        pose: Optional[np.ndarray] = None,
    ) -> bool:
        """Add a camera to the scene."""
        if not self._is_running:
            return False
        
        if name in self._cameras:
            print(f"[RenderEnginePyrender] Camera '{name}' already exists")
            return False

        # Cameras share one viewport, so their aspect ratios must match
        for other in self._cameras.values():
            o = other.intrinsics
            if abs(intrinsics.width * o.height - o.width * intrinsics.height) > \
                    1e-3 * o.width * o.height:
                print(f"[RenderEnginePyrender] Camera '{name}' ({intrinsics.width}x"
                      f"{intrinsics.height}) differs in aspect ratio from '{other.name}'")
                return False
        
        try:
            # Create pyrender camera with intrinsics
            camera = pyrender.IntrinsicsCamera(
                fx=intrinsics.fx,
                fy=intrinsics.fy,
                cx=intrinsics.cx,
                cy=intrinsics.cy,
                znear=intrinsics.near,
                zfar=intrinsics.far,
            )
            
            # Create camera node
            camera_pose = pose if pose is not None else np.eye(4)
            camera_node = pyrender.Node(camera=camera, matrix=camera_pose, name=name)
            self._scene.add_node(camera_node)
            self._camera_nodes[name] = camera_node
            
            # Store camera info
            self._cameras[name] = RenderCamera(
                name=name,
                frame_id=frame_id,
                intrinsics=intrinsics,
                pose=camera_pose,
            )
            
            print(f"[RenderEnginePyrender] Added camera '{name}' ({intrinsics.width}x{intrinsics.height})")
            return True
            
        except Exception as e:
            print(f"[RenderEnginePyrender] Failed to add camera '{name}': {e}")
            return False
    
    def remove_camera(self, name: str) -> bool:
        """Remove a camera from the scene."""
        if name not in self._cameras:
            return False
        
        # Remove node
        if name in self._camera_nodes:
            try:
                self._scene.remove_node(self._camera_nodes[name])
            except Exception:
                pass
            del self._camera_nodes[name]
        
        del self._cameras[name]
        self._render_scale.pop(name, None)
        return True
    
    def update_camera_pose(
        self,
        name: str,
        pose: np.ndarray,
    ) -> None:
        """Update a camera's pose.

        The pose is a 4×4 camera-to-world matrix in **OpenGL convention**
        (X-right, Y-up, camera looks down −Z).  This is the same convention
        used by ``add_camera`` and ``look_at_matrix``.
        """
        if name not in self._cameras or name not in self._camera_nodes:
            return
        
        try:
            self._scene.set_pose(self._camera_nodes[name], pose)
            self._cameras[name].pose = pose
        except Exception as e:
            print(f"[RenderEnginePyrender] Failed to update camera pose '{name}': {e}")
    
    def _viewport_size(self) -> Tuple[int, int]:
        """The shared renderer viewport: the largest width and height among the cameras."""
        sizes = [cam.intrinsics for cam in self._cameras.values()]
        return max(i.width for i in sizes), max(i.height for i in sizes)

    def render_camera(self, name: str) -> Tuple[Optional[np.ndarray], Optional[np.ndarray]]:
        """
        Render images from a camera.
        
        All cameras share one renderer sized to the largest camera; smaller cameras are
        rendered with scaled intrinsics and resized to their native resolution.
        
        Returns:
            Tuple of (color_image, depth_image):
            - color_image: HxWx3 uint8 RGB array
            - depth_image: HxW float32 array in meters
        """
        import time as _time
        
        if name not in self._cameras or name not in self._camera_nodes:
            return (None, None)
        
        try:
            camera_info = self._cameras[name]
            camera_node = self._camera_nodes[name]
            intrinsics = camera_info.intrinsics
            
            # Get required size
            width = intrinsics.width
            height = intrinsics.height
            
            # -----------------------------------------------------------
            # Renderer lifecycle: one shared renderer at the largest camera size.
            #
            # A mesh binds to the GL context that first draws it, and switching the
            # renderer size recreates that context (~40 ms on NVIDIA). Every camera is
            # therefore rendered at the shared viewport, with intrinsics scaled to match,
            # and resized to its native size below.
            #
            # Mesa/llvmpipe leaks ~185 MB of C-heap per render cycle
            # (gallivm JIT metadata, lp_scene data blocks, pipe_transfer
            # staging buffers).  Periodic destruction of the entire
            # OffscreenRenderer (= OpenGL context) is the only way to
            # reclaim this memory.  After recreation, pyrender's
            # Renderer._update_context() automatically re-uploads all
            # mesh VAOs/VBOs to the fresh GL context.
            # -----------------------------------------------------------
            view_w, view_h = self._viewport_size()
            self._render_cycle_count += 1
            need_recycle = (
                self._renderer is not None
                and self._renderer_recycle_interval > 0
                and self._render_cycle_count % self._renderer_recycle_interval == 0
            )
            need_create = (
                self._renderer is None
                or self._renderer_size != (view_w, view_h)
                or need_recycle
            )
            if need_create:
                t0 = _time.perf_counter()
                # Delete old renderer if it exists
                if self._renderer is not None:
                    try:
                        self._renderer.delete()
                    except Exception:
                        pass
                    self._renderer = None
                    self._renderer_size = (0, 0)
                
                # Force C-library to return freed heap pages to the OS.
                # After OffscreenRenderer.delete() tears down the Mesa
                # context, the freed C-heap blocks become trimmable.
                try:
                    import ctypes as _ct
                    _ct.CDLL('libc.so.6').malloc_trim(0)
                except Exception:
                    pass
                
                # Create new renderer with required size
                self._renderer = pyrender.OffscreenRenderer(
                    viewport_width=view_w,
                    viewport_height=view_h,
                )
                self._renderer_size = (view_w, view_h)
                self._profiling['renderer_create'].append((_time.perf_counter() - t0) * 1000.0)
                if need_recycle:
                    print(f"[RenderEnginePyrender] Recycled renderer at cycle {self._render_cycle_count} (Mesa leak mitigation)")
            
            # Scale the intrinsics to the shared viewport, once per change of scale
            scale = view_w / width
            if self._render_scale.get(name) != scale:
                camera_node.camera = pyrender.IntrinsicsCamera(
                    fx=intrinsics.fx * scale,
                    fy=intrinsics.fy * scale,
                    cx=intrinsics.cx * scale,
                    cy=intrinsics.cy * scale,
                    znear=intrinsics.near,
                    zfar=intrinsics.far,
                )
                self._render_scale[name] = scale
            
            # Set this camera as the main camera for rendering
            t0 = _time.perf_counter()
            self._scene.main_camera_node = camera_node
            self._profiling['set_main_camera'].append((_time.perf_counter() - t0) * 1000.0)
            
            # Render from this camera with smooth shading
            # Performance notes:
            #   - SHADOWS_* flags are very expensive (can cut FPS by 50-80%), disabled for real-time
            #   - FLAT flag forces flat shading, omitted for smooth appearance
            #   - Only RGBA flag for fast rendering with good quality
            t0 = _time.perf_counter()
            color, depth = self._renderer.render(
                self._scene, 
                flags=pyrender.RenderFlags.RGBA,
            )
            self._profiling['render_call'].append((_time.perf_counter() - t0) * 1000.0)
            
            # -----------------------------------------------------------
            # Copy into pre-allocated buffers to avoid heap fragmentation.
            #
            # pyrender's _read_main_framebuffer creates new Python bytes
            # objects (via glReadPixels) and numpy views on every frame.
            # These ~3 MB allocations fragment glibc's heap because they
            # fall below the default MALLOC_MMAP_THRESHOLD (128 KB) —
            # the sbrk pool grows but freed pages are never returned to
            # the OS, causing RSS to climb ~3 MB/frame indefinitely.
            #
            # By copying into stable, pre-allocated arrays we ensure the
            # transient pyrender arrays can be freed immediately and the
            # large stable buffers stay at fixed addresses.
            # -----------------------------------------------------------
            t0 = _time.perf_counter()
            # Ensure pre-allocated color buffer exists
            if name not in self._color_buf or self._color_buf[name].shape[:2] != (height, width):
                self._color_buf[name] = np.empty((height, width, 3), dtype=np.uint8)
            # OSMesa (supports_framebuffers=False) returns RGB (3ch) via
            # read_color_buf(); EGL (supports_framebuffers=True) returns
            # RGBA (4ch) via _read_main_framebuffer when RGBA flag is set.
            # Detect channel count to use the correct conversion.
            if color.shape[:2] == (height, width):
                if color.ndim == 3 and color.shape[2] == 4:
                    cv2.cvtColor(color, cv2.COLOR_RGBA2RGB, dst=self._color_buf[name])
                else:
                    np.copyto(self._color_buf[name], color)
            else:
                # Rendered at the shared viewport: convert, then area-average to native size
                rgb = cv2.cvtColor(color, cv2.COLOR_RGBA2RGB) if color.shape[2] == 4 else color
                cv2.resize(rgb, (width, height), dst=self._color_buf[name],
                           interpolation=cv2.INTER_AREA)
            color_rgb = self._color_buf[name]
            del color  # free transient pyrender buffer immediately
            self._profiling['color_copy'].append((_time.perf_counter() - t0) * 1000.0)
            
            t0 = _time.perf_counter()
            # Ensure pre-allocated depth buffer exists
            if name not in self._depth_buf or self._depth_buf[name].shape != (height, width):
                self._depth_buf[name] = np.empty((height, width), dtype=np.float32)
            if depth.shape == (height, width):
                np.copyto(self._depth_buf[name], depth)
            else:
                # Nearest sample: averaging depth across object edges invents surfaces
                cv2.resize(depth, (width, height), dst=self._depth_buf[name],
                           interpolation=cv2.INTER_NEAREST)
            depth_out = self._depth_buf[name]
            del depth  # free transient pyrender depth buffer immediately
            self._profiling['depth_copy'].append((_time.perf_counter() - t0) * 1000.0)
            
            # NOTE: Per-frame gc.collect() / malloc_trim() is NOT needed here.
            # The major leak (~185 MB/frame) is inside Mesa/llvmpipe C code
            # that only releases memory when the GL context is destroyed.
            # The periodic renderer recycling above handles that.
            # Per-frame malloc_trim is counterproductive (heap thrashing).
            
            # Store in camera object
            self._cameras[name].color_image = color_rgb
            self._cameras[name].depth_image = depth_out
            
            return (color_rgb, depth_out)
            
        except Exception as e:
            print(f"[RenderEnginePyrender] Render failed for camera '{name}': {e}")
            import traceback
            traceback.print_exc()
            return (None, None)
    
    def get_camera_images(self, name: str) -> Tuple[Optional[np.ndarray], Optional[np.ndarray], Optional[np.ndarray]]:
        """Get the last rendered images without re-rendering."""
        if name not in self._cameras:
            return (None, None, None)
        
        cam = self._cameras[name]
        return (cam.color_image, cam.depth_image, cam.semantic_image)
    
    def set_background_color(self, color: Tuple[float, float, float]) -> None:
        """Set the scene background color."""
        if self._scene is not None:
            self._scene.bg_color = [color[0], color[1], color[2], 1.0]
    
    def add_light(
        self,
        name: str,
        light_type: str = "directional",
        position: Tuple[float, float, float] = (0, 0, 5),
        intensity: float = 1.0,
        color: Tuple[float, float, float] = (1, 1, 1),
    ) -> bool:
        """Add a light to the scene."""
        if not self._is_running:
            return False
        
        try:
            if light_type == "directional":
                light = pyrender.DirectionalLight(color=list(color), intensity=intensity)
            elif light_type == "point":
                light = pyrender.PointLight(color=list(color), intensity=intensity)
            elif light_type == "spot":
                light = pyrender.SpotLight(
                    color=list(color),
                    intensity=intensity,
                    innerConeAngle=0.1,
                    outerConeAngle=0.5,
                )
            else:
                print(f"[RenderEnginePyrender] Unknown light type: {light_type}")
                return False
            
            pose = np.eye(4)
            pose[:3, 3] = position
            node = self._scene.add(light, pose=pose, name=name)
            self._directional_lights.append(node)
            
            return True
            
        except Exception as e:
            print(f"[RenderEnginePyrender] Failed to add light '{name}': {e}")
            return False
