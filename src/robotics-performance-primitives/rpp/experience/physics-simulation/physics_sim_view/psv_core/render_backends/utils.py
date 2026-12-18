# Copyright (c) 2025 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""
Utility functions for render backends.

Provides shared functionality for path resolution, mesh loading, coordinate
transformations, and headless rendering setup.
"""

import os
import sys
import xml.etree.ElementTree as ET
from typing import Optional, Tuple, List, Any
import numpy as np

try:
    from ament_index_python.packages import get_package_share_directory
    HAS_AMENT = True
except ImportError:
    HAS_AMENT = False

try:
    import trimesh
    HAS_TRIMESH = True
except ImportError:
    HAS_TRIMESH = False

try:
    from scipy.spatial.transform import Rotation
    HAS_SCIPY = True
except ImportError:
    HAS_SCIPY = False


# -----------------------------------------------------------------------------
# Number Formatting
# -----------------------------------------------------------------------------

def format_number(n: int) -> str:
    """
    Format a number in human-friendly format.
    
    Args:
        n: Integer to format
        
    Returns:
        Formatted string (e.g., 14268 -> "14.3k", 1500000 -> "1.5M")
    """
    if n < 1000:
        return str(n)
    elif n < 1_000_000:
        return f"{n / 1000:.1f}k"
    elif n < 1_000_000_000:
        return f"{n / 1_000_000:.1f}M"
    else:
        return f"{n / 1_000_000_000:.1f}B"


# -----------------------------------------------------------------------------
# Path Resolution
# -----------------------------------------------------------------------------

def resolve_package_path(path: str) -> Optional[str]:
    """
    Resolve a ROS package:// or file:// path to an absolute path.
    
    Args:
        path: Path string, can be:
            - package://package_name/relative/path
            - file:///absolute/path
            - /absolute/path
            - relative/path
    
    Returns:
        Absolute path string, or None if resolution failed.
    """
    if not path:
        return None
    
    if path.startswith("package://"):
        if not HAS_AMENT:
            print(f"Warning: Cannot resolve package:// path without ament: {path}")
            return None
        
        parts = path.replace("package://", "").split("/", 1)
        if len(parts) != 2:
            return None
        
        pkg_name, rel_path = parts
        try:
            pkg_path = get_package_share_directory(pkg_name)
            return os.path.join(pkg_path, rel_path)
        except Exception as e:
            print(f"Error resolving package path {path}: {e}")
            return None
    
    elif path.startswith("file://"):
        return path[7:]
    
    elif os.path.isabs(path):
        return path
    
    else:
        # Relative path - return as-is and let caller handle
        return path


def is_primitive_mesh(mesh_resource: str) -> bool:
    """Check if a mesh resource is a primitive type."""
    return mesh_resource.startswith("primitive:")


def parse_primitive_type(mesh_resource: str) -> Tuple[str, dict]:
    """
    Parse a primitive mesh resource string.
    
    Args:
        mesh_resource: String like "primitive:box", "primitive:sphere", etc.
        
    Returns:
        Tuple of (primitive_type, params_dict)
    """
    if not is_primitive_mesh(mesh_resource):
        return ("", {})
    
    prim_type = mesh_resource.split(":")[1].lower()
    # Could parse additional params like "primitive:box:1.0,0.5,0.5" in future
    return (prim_type, {})


# -----------------------------------------------------------------------------
# Mesh Loading with Collada Handling
# -----------------------------------------------------------------------------

def get_collada_scale(file_path: str) -> float:
    """
    Extract the unit scale factor from a Collada (.dae) file.
    
    Many CAD tools export Collada files with units in millimeters,
    but declare meter=0.001 in the asset metadata.
    
    Args:
        file_path: Path to the .dae file
        
    Returns:
        Scale factor to convert to meters (1.0 if not specified)
    """
    try:
        tree = ET.parse(file_path)  # nosec B314: local robot or scene model file, not untrusted input
        root = tree.getroot()
        
        # Collada uses namespaces
        ns = {'c': 'http://www.collada.org/2005/11/COLLADASchema'}
        
        # Try with namespace first
        unit_elem = root.find('.//c:asset/c:unit', ns)
        if unit_elem is not None:
            meter = unit_elem.get('meter')
            if meter:
                return float(meter)
        
        # Fallback: try without namespace (some files don't use it properly)
        for child in root:
            if 'asset' in child.tag:
                for item in child:
                    if 'unit' in item.tag:
                        meter = item.get('meter')
                        if meter:
                            return float(meter)
        
        return 1.0
    except Exception:
        return 1.0


def get_collada_up_axis(file_path: str) -> str:
    """
    Get the up_axis from a Collada file.
    
    Args:
        file_path: Path to the .dae file
        
    Returns:
        "Y_UP", "Z_UP", or "X_UP" (defaults to "Z_UP")
    """
    try:
        tree = ET.parse(file_path)  # nosec B314: local robot or scene model file, not untrusted input
        root = tree.getroot()
        
        ns = {'c': 'http://www.collada.org/2005/11/COLLADASchema'}
        
        up_elem = root.find('.//c:asset/c:up_axis', ns)
        if up_elem is not None and up_elem.text:
            return up_elem.text.strip()
        
        # Fallback without namespace
        for child in root:
            if 'asset' in child.tag:
                for item in child:
                    if 'up_axis' in item.tag:
                        return item.text.strip() if item.text else "Z_UP"
        
        return "Z_UP"
    except Exception:
        return "Z_UP"


def load_mesh(
    path: str,
    apply_collada_fixes: bool = True,
    cache: Optional[dict] = None,
) -> Optional[Any]:
    """
    Load a mesh from file with automatic format handling.
    
    Handles:
    - OBJ, STL, PLY, DAE (Collada), GLTF/GLB
    - Automatic Collada unit conversion
    - Scene merging for multi-geometry files with scene transforms preserved
    
    Args:
        path: Absolute path to the mesh file
        apply_collada_fixes: Whether to apply Collada-specific fixes
        cache: Optional dict to use as mesh cache
        
    Returns:
        trimesh.Trimesh object or None if loading failed
    """
    if not HAS_TRIMESH:
        print("Error: trimesh not installed")
        return None
    
    if not path or not os.path.exists(path):
        return None
    
    # Check cache
    if cache is not None and path in cache:
        mesh = cache[path]
        return mesh.copy() if hasattr(mesh, 'copy') else mesh
    
    try:
        # colcon --symlink-install links each file separately: MTL/texture siblings are only
        # found next to the real file.
        mesh = trimesh.load(os.path.realpath(path))
        
        # Handle Scene objects (multi-geometry files like Collada)
        if isinstance(mesh, trimesh.Scene):
            if len(mesh.geometry) > 0:
                # Bake per-material diffuse colours into vertex colours
                # BEFORE merging so that multi-material OBJ+MTL meshes
                # preserve their two-tone (or N-tone) appearance.
                # Without this, to_geometry() averages the materials and
                # the mesh renders as a single uniform colour.
                for geom in mesh.geometry.values():
                    if (geom.visual.kind == 'texture'
                            and hasattr(geom.visual, 'material')
                            and hasattr(geom.visual.material, 'diffuse')):
                        diffuse = geom.visual.material.diffuse
                        vc = np.tile(
                            diffuse, (len(geom.vertices), 1)
                        ).astype(np.uint8)
                        geom.visual = trimesh.visual.ColorVisuals(
                            vertex_colors=vc)
                # Use to_geometry() which applies scene-graph transforms
                # (translations/rotations baked into the Collada hierarchy)
                # before merging.  The old path
                #   concatenate(tuple(scene.geometry.values()))
                # discarded those transforms, causing mesh displacement.
                mesh = mesh.to_geometry()
            else:
                return None
        elif (mesh.visual.kind == 'texture'
              and hasattr(mesh.visual, 'material')
              and hasattr(mesh.visual.material, 'diffuse')):
            # Single-material OBJ: bake material diffuse into vertex
            # colours so that pyrender (and other backends) can render
            # the colour without relying on the material object.
            diffuse = mesh.visual.material.diffuse
            vc = np.tile(
                diffuse, (len(mesh.vertices), 1)
            ).astype(np.uint8)
            mesh.visual = trimesh.visual.ColorVisuals(vertex_colors=vc)
        
        # Apply Collada-specific fixes
        if apply_collada_fixes and path.lower().endswith('.dae'):
            # Apply unit scale
            collada_scale = get_collada_scale(path)
            if collada_scale != 1.0:
                mesh.apply_scale(collada_scale)
            
            # Check for unreasonable size (likely mm vs m issue)
            try:
                extents = mesh.extents
                max_extent = np.max(extents)
                if max_extent > 50.0:
                    print(f"[WARNING] Mesh {path} seems large (max extent: {max_extent:.2f}m), "
                          f"applying 0.001 scale correction")
                    mesh.apply_scale(0.001)
            except Exception:
                pass
        
        # Cache the mesh
        if cache is not None:
            cache[path] = mesh
        
        return mesh
        
    except Exception as e:
        print(f"Error loading mesh {path}: {e}")
        return None


def _has_texture_image(geom) -> bool:
    """Check whether a trimesh geometry has a real texture image (not just a flat diffuse color)."""
    if not HAS_TRIMESH:
        return False
    if not isinstance(geom.visual, trimesh.visual.TextureVisuals):
        return False
    mat = geom.visual.material
    if mat is None:
        return False
    # PBRMaterial stores the texture in baseColorTexture
    if isinstance(mat, trimesh.visual.texture.PBRMaterial):
        return mat.baseColorTexture is not None
    # SimpleMaterial stores it in .image
    if hasattr(mat, 'image') and mat.image is not None:
        return True
    return False


def load_mesh_with_textures(
    path: str,
    apply_collada_fixes: bool = True,
    cache: Optional[dict] = None,
) -> Optional[List[Any]]:
    """Load a mesh preserving texture images and UV coordinates.

    Unlike :func:`load_mesh`, this function does **not** bake
    ``TextureVisuals`` into flat vertex colours.  When the file contains
    actual texture images (diffuse maps, PBR base-color textures, etc.)
    it returns the individual sub-meshes with their ``TextureVisuals``
    intact so that downstream renderers (pyrender, etc.) can create
    proper textured materials.

    Returns:
        A list of ``trimesh.Trimesh`` objects (one per geometry in the
        file, each with scene-graph transforms already applied).  For
        non-textured meshes the list contains a single element identical
        to what :func:`load_mesh` would return.  Returns ``None`` on
        failure.
    """
    if not HAS_TRIMESH:
        return None
    if not path or not os.path.exists(path):
        return None

    # Cache key differs from load_mesh to avoid conflicts
    cache_key = ('textured', path)
    if cache is not None and cache_key in cache:
        cached = cache[cache_key]
        return [m.copy() for m in cached]

    try:
        loaded = trimesh.load(os.path.realpath(path))
    except Exception as e:
        print(f"Error loading mesh {path}: {e}")
        return None

    def _apply_collada_fixes_to_meshes(meshes, filepath):
        """Apply Collada-specific unit scale fixes in-place."""
        if not apply_collada_fixes or not filepath.lower().endswith('.dae'):
            return
        collada_scale = get_collada_scale(filepath)
        for m in meshes:
            if collada_scale != 1.0:
                m.apply_scale(collada_scale)

    try:
        if isinstance(loaded, trimesh.Scene):
            if len(loaded.geometry) == 0:
                return None

            # Check if ANY sub-geometry has a real texture image
            has_real_texture = any(
                _has_texture_image(g) for g in loaded.geometry.values()
            )

            if has_real_texture:
                # ---- Texture-preserving path ----
                # Extract each geometry with its scene-graph transform applied,
                # keeping TextureVisuals (UVs + images) intact.
                result = []
                for node_name in loaded.graph.nodes_geometry:
                    transform, geometry_name = loaded.graph[node_name]
                    geom = loaded.geometry[geometry_name].copy()
                    geom.apply_transform(transform)
                    result.append(geom)

                if not result:
                    return None

                _apply_collada_fixes_to_meshes(result, path)

                # Cache (before returning copies)
                if cache is not None:
                    cache[cache_key] = result
                return [m.copy() for m in result]
            else:
                # No real textures — fall back to flat colour baking + merge
                flat = load_mesh(path, apply_collada_fixes=apply_collada_fixes, cache=cache)
                return [flat] if flat is not None else None
        else:
            # Single geometry
            if _has_texture_image(loaded):
                _apply_collada_fixes_to_meshes([loaded], path)
                if cache is not None:
                    cache[cache_key] = [loaded]
                return [loaded.copy()]
            else:
                flat = load_mesh(path, apply_collada_fixes=apply_collada_fixes, cache=cache)
                return [flat] if flat is not None else None
    except Exception as e:
        print(f"Error processing textured mesh {path}: {e}")
        # Fallback — return non-textured version
        flat = load_mesh(path, apply_collada_fixes=apply_collada_fixes, cache=cache)
        return [flat] if flat is not None else None


def create_primitive_mesh(
    prim_type: str,
    scale: Tuple[float, float, float] = (1.0, 1.0, 1.0),
) -> Optional[Any]:
    """
    Create a canonical primitive mesh.
    
    Args:
        prim_type: One of 'box', 'sphere', 'cylinder', 'capsule'
        scale: Retained for API compatibility. Backends apply this once to
            the returned unit primitive.
        
    Returns:
        trimesh.Trimesh object or None
    """
    if not HAS_TRIMESH:
        return None
    
    try:
        if prim_type == "box":
            mesh = trimesh.creation.box(extents=[1.0, 1.0, 1.0])
        elif prim_type == "sphere":
            mesh = trimesh.creation.icosphere(radius=1.0, subdivisions=2)
        elif prim_type == "cylinder":
            mesh = trimesh.creation.cylinder(radius=1.0, height=1.0)
        elif prim_type == "capsule":
            mesh = trimesh.creation.capsule(radius=1.0, height=1.0)
        else:
            print(f"Unknown primitive type: {prim_type}")
            return None
        
        return mesh
        
    except Exception as e:
        print(f"Error creating primitive {prim_type}: {e}")
        return None


# -----------------------------------------------------------------------------
# Coordinate Transformations
# -----------------------------------------------------------------------------

def pose_to_matrix(
    position: Tuple[float, float, float],
    orientation: Tuple[float, float, float, float],
) -> np.ndarray:
    """
    Convert position and quaternion to 4x4 transformation matrix.
    
    Args:
        position: (x, y, z) translation
        orientation: (qx, qy, qz, qw) quaternion (ROS convention)
        
    Returns:
        4x4 numpy array transformation matrix
    """
    matrix = np.eye(4)
    matrix[:3, 3] = position
    
    if HAS_SCIPY:
        # scipy uses xyzw order
        rot = Rotation.from_quat(orientation)
        matrix[:3, :3] = rot.as_matrix()
    else:
        # Manual quaternion to matrix conversion
        qx, qy, qz, qw = orientation
        matrix[:3, :3] = np.array([
            [1 - 2*(qy*qy + qz*qz), 2*(qx*qy - qz*qw), 2*(qx*qz + qy*qw)],
            [2*(qx*qy + qz*qw), 1 - 2*(qx*qx + qz*qz), 2*(qy*qz - qx*qw)],
            [2*(qx*qz - qy*qw), 2*(qy*qz + qx*qw), 1 - 2*(qx*qx + qy*qy)],
        ])
    
    return matrix


def pose_to_matrix_wxyz(
    position: Tuple[float, float, float],
    wxyz: Tuple[float, float, float, float],
) -> np.ndarray:
    """
    Convert position and wxyz quaternion to 4x4 transformation matrix.
    
    Args:
        position: (x, y, z) translation
        wxyz: (w, x, y, z) quaternion (viser convention)
        
    Returns:
        4x4 numpy array transformation matrix
    """
    # Convert wxyz to xyzw for pose_to_matrix
    xyzw = (wxyz[1], wxyz[2], wxyz[3], wxyz[0])
    return pose_to_matrix(position, xyzw)


def matrix_to_pose(matrix: np.ndarray) -> Tuple[Tuple[float, float, float], Tuple[float, float, float, float]]:
    """
    Convert 4x4 transformation matrix to position and quaternion.
    
    Args:
        matrix: 4x4 numpy array transformation matrix
        
    Returns:
        Tuple of (position, orientation) where orientation is (qx, qy, qz, qw)
    """
    position = tuple(matrix[:3, 3].tolist())
    
    if HAS_SCIPY:
        rot = Rotation.from_matrix(matrix[:3, :3])
        quat = tuple(rot.as_quat().tolist())  # xyzw
    else:
        # Simplified extraction (may have numerical issues)
        # Using method from: https://www.euclideanspace.com/maths/geometry/rotations/conversions/matrixToQuaternion/
        m = matrix[:3, :3]
        trace = np.trace(m)
        if trace > 0:
            s = 0.5 / np.sqrt(trace + 1.0)
            w = 0.25 / s
            x = (m[2, 1] - m[1, 2]) * s
            y = (m[0, 2] - m[2, 0]) * s
            z = (m[1, 0] - m[0, 1]) * s
        else:
            if m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
                s = 2.0 * np.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2])
                w = (m[2, 1] - m[1, 2]) / s
                x = 0.25 * s
                y = (m[0, 1] + m[1, 0]) / s
                z = (m[0, 2] + m[2, 0]) / s
            elif m[1, 1] > m[2, 2]:
                s = 2.0 * np.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2])
                w = (m[0, 2] - m[2, 0]) / s
                x = (m[0, 1] + m[1, 0]) / s
                y = 0.25 * s
                z = (m[1, 2] + m[2, 1]) / s
            else:
                s = 2.0 * np.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1])
                w = (m[1, 0] - m[0, 1]) / s
                x = (m[0, 2] + m[2, 0]) / s
                y = (m[1, 2] + m[2, 1]) / s
                z = 0.25 * s
        quat = (x, y, z, w)
    
    return position, quat


def ros_to_opengl_camera(pose: np.ndarray) -> np.ndarray:
    """
    Convert a ROS camera pose to OpenGL camera convention.
    
    ROS optical frame: X-right, Y-down, Z-forward
    OpenGL camera: X-right, Y-up, Z-back (looking towards -Z)
    
    Args:
        pose: 4x4 ROS camera pose matrix
        
    Returns:
        4x4 OpenGL camera pose matrix
    """
    # Rotation of 180 degrees around X axis
    flip = np.diag([1, -1, -1, 1]).astype(float)
    return pose @ flip


def opengl_to_ros_camera(pose: np.ndarray) -> np.ndarray:
    """
    Convert an OpenGL camera pose to ROS camera convention.
    
    Args:
        pose: 4x4 OpenGL camera pose matrix
        
    Returns:
        4x4 ROS camera pose matrix
    """
    # Same rotation (180 around X is its own inverse)
    return ros_to_opengl_camera(pose)


# -----------------------------------------------------------------------------
# Headless Rendering Detection and Setup
# -----------------------------------------------------------------------------

class HeadlessRenderingContext:
    """
    Context manager for setting up headless rendering with EGL or OSMesa.
    
    Pyrender requires either EGL or OSMesa for offscreen rendering without
    a display. This class detects the available backend and configures it.
    
    Usage:
        with HeadlessRenderingContext() as ctx:
            if ctx.is_available:
                # Create pyrender renderer
                pass
    """
    
    def __init__(self, prefer_egl: bool = True):
        """
        Initialize the headless context.
        
        Args:
            prefer_egl: If True, prefer EGL over OSMesa when both available
        """
        self.prefer_egl = prefer_egl
        self.backend = None
        self.is_available = False
        self._original_env = {}
    
    def __enter__(self):
        self._detect_and_configure()
        return self
    
    def __exit__(self, exc_type, exc_val, exc_tb):
        # Restore original environment
        for key, value in self._original_env.items():
            if value is None:
                os.environ.pop(key, None)
            else:
                os.environ[key] = value
        return False
    
    def _detect_and_configure(self):
        """Detect available headless rendering backend and configure it.

        Priority order (when ``prefer_egl=True``):
                1. EGL  — GPU-accelerated, fastest (requires a working EGL ICD
                    and accessible render nodes, including Intel Mesa)
            2. OSMesa — CPU software renderer, always works if installed
            3. pyglet — only when a display (``$DISPLAY``) is available
        """
        import logging
        log = logging.getLogger(__name__)

        has_display = os.environ.get('DISPLAY') is not None

        # --- probe backends ---
        egl_available = self._check_egl()
        osmesa_available = self._check_osmesa()

        log.debug("Headless backend probe: EGL=%s  OSMesa=%s  DISPLAY=%s",
                  egl_available, osmesa_available, has_display)

        if self.prefer_egl and egl_available:
            self.backend = 'egl'
            self._configure_egl()
            self.is_available = True
        elif osmesa_available:
            self.backend = 'osmesa'
            self._configure_osmesa()
            self.is_available = True
            if self.prefer_egl and not egl_available:
                log.info(
                    "EGL is not functional in this environment — falling "
                    "back to OSMesa (CPU).  For GPU-accelerated rendering "
                    "ensure the NVIDIA EGL ICD (libnvidia-gl / "
                    "libEGL_nvidia.so.0) is installed and /dev/dri/* "
                    "render nodes are accessible."
                )
        elif egl_available:
            self.backend = 'egl'
            self._configure_egl()
            self.is_available = True
        elif has_display:
            self.backend = 'pyglet'
            self.is_available = True
        else:
            log.warning(
                "No headless rendering backend available.  "
                "Install libosmesa6-dev + PyOpenGL>=3.1.7 for OSMesa, "
                "or configure NVIDIA EGL for GPU rendering."
            )
            self.is_available = False
    
    def _check_egl(self) -> bool:
        """Check if EGL is functionally available for pyrender.

        Spawns a subprocess that exercises pyrender's actual EGL platform
        code (``pyrender.platforms.egl.EGLPlatform``).  This catches the
        common failure mode where EGL libraries exist but the GPU is not
        accessible from the container (missing NVIDIA EGL ICD, wrong
        permissions on ``/dev/dri/*``, etc.).

        Returns ``True`` only when a pyrender ``OffscreenRenderer`` can
        be created and torn down without error.
        """
        import subprocess
        import sys

        # Quick file-existence pre-check — avoids spawning a subprocess
        # when there are clearly no EGL libraries installed at all.
        has_egl_lib = any(
            os.path.exists(p)
            for p in (
                '/usr/lib/x86_64-linux-gnu/libEGL_nvidia.so.0',
                '/usr/lib/x86_64-linux-gnu/libEGL.so.1',
                '/usr/lib/x86_64-linux-gnu/libEGL_mesa.so.0',
            )
        )
        if not has_egl_lib:
            return False

        # Functional test — try creating a real pyrender OffscreenRenderer.
        # This goes through pyrender's EGL platform init which uses
        # PyOpenGL's error-checked wrappers (the same code path that
        # would fail at runtime).
        test_script = (
            "import os, sys\n"
            "os.environ['PYOPENGL_PLATFORM'] = 'egl'\n"
            "try:\n"
            "    import pyrender\n"
            "    r = pyrender.OffscreenRenderer(64, 64)\n"
            "    r.delete()\n"
            "    sys.exit(0)\n"
            "except Exception:\n"
            "    sys.exit(1)\n"
        )
        try:
            result = subprocess.run(
                [sys.executable, '-c', test_script],
                capture_output=True, timeout=15,
            )
            return result.returncode == 0
        except Exception:
            return False

    def _check_osmesa(self) -> bool:
        """Check if OSMesa is available for pyrender.

        Verifies both the native ``libOSMesa`` shared library *and* that
        pyrender can create an ``OffscreenRenderer`` with the OSMesa
        backend.  The test runs in a subprocess to avoid polluting the
        parent process' OpenGL platform state.
        """
        import subprocess
        import sys

        # Quick file-existence pre-check
        osmesa_paths = [
            '/usr/lib/x86_64-linux-gnu/libOSMesa.so',
            '/usr/lib/x86_64-linux-gnu/libOSMesa.so.8',
            '/usr/lib/libOSMesa.so',
        ]
        if not any(os.path.exists(p) for p in osmesa_paths):
            return False

        test_script = (
            "import os, sys\n"
            "os.environ['PYOPENGL_PLATFORM'] = 'osmesa'\n"
            "try:\n"
            "    import pyrender\n"
            "    r = pyrender.OffscreenRenderer(64, 64)\n"
            "    r.delete()\n"
            "    sys.exit(0)\n"
            "except Exception:\n"
            "    sys.exit(1)\n"
        )
        try:
            result = subprocess.run(
                [sys.executable, '-c', test_script],
                capture_output=True, timeout=15,
            )
            return result.returncode == 0
        except Exception:
            return False
    
    def _configure_egl(self):
        """Configure environment for EGL rendering."""
        self._original_env['PYOPENGL_PLATFORM'] = os.environ.get('PYOPENGL_PLATFORM')
        self._original_env['EGL_PLATFORM'] = os.environ.get('EGL_PLATFORM')
        self._original_env['PYOPENGL_USE_ACCELERATE'] = os.environ.get(
            'PYOPENGL_USE_ACCELERATE'
        )
        os.environ['PYOPENGL_PLATFORM'] = 'egl'
        os.environ['EGL_PLATFORM'] = 'surfaceless'
        # PyOpenGL 3.1.0's accelerated glGenTextures wrapper is incompatible
        # with the textured pyrender path on current NumPy/Python stacks.
        os.environ['PYOPENGL_USE_ACCELERATE'] = '0'
    
    def _configure_osmesa(self):
        """Configure environment for OSMesa rendering."""
        self._original_env['PYOPENGL_PLATFORM'] = os.environ.get('PYOPENGL_PLATFORM')
        os.environ['PYOPENGL_PLATFORM'] = 'osmesa'


def detect_headless_backend() -> Optional[str]:
    """
    Detect the best available headless rendering backend.
    
    Returns:
        'egl', 'osmesa', 'pyglet' (if display available), or None
    """
    with HeadlessRenderingContext() as ctx:
        return ctx.backend


def setup_headless_rendering(prefer_egl: bool = True) -> Optional[str]:
    """
    Set up the environment for headless rendering.
    
    This should be called before importing pyrender.  It probes EGL and
    OSMesa via subprocess-based functional tests and, if a working
    backend is found, persistently sets ``PYOPENGL_PLATFORM`` in the
    current process's environment.
    
    Args:
        prefer_egl: If True, prefer EGL over OSMesa
        
    Returns:
        The backend name ('egl', 'osmesa', 'pyglet') or None
    """
    ctx = HeadlessRenderingContext(prefer_egl=prefer_egl)
    ctx._detect_and_configure()
    return ctx.backend
