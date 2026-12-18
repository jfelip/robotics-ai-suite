# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""SAPIEN render backend: Vulkan rasterizer with PBR, shadows and metric depth.

Uses the SAPIEN 3 renderer (C++ and Vulkan) through its Python package. All
cameras share one scene. The scene is uploaded to the GPU once per frame, by
the first camera rendered after a pose change, so every camera of a frame sees
the same simulation state. Color is read back as 8-bit RGBA and depth as one
32-bit float channel, which keeps the per-camera readback small.
"""

import hashlib
import os
import tempfile
import time
from typing import Any, Dict, List, Optional, Set, Tuple

import cv2
import numpy as np

from .generic_render_engine import (
    CameraIntrinsics,
    GenericRenderEngine,
    LinkState,
    RenderBody,
    RenderCamera,
    RenderEngineCapabilities,
    RenderMode,
)
from .utils import (
    create_primitive_mesh,
    is_primitive_mesh,
    load_mesh_with_textures,
    parse_primitive_type,
    pose_to_matrix,
    resolve_package_path,
)

sapien = None  # Imported in start(); importing this module needs no GPU.

# OpenGL camera (x right, y up, looks along -z) to SAPIEN camera
# (x forward, y left, z up).
_GL_TO_SAPIEN = np.array([
    [0.0, -1.0, 0.0, 0.0],
    [0.0, 0.0, 1.0, 0.0],
    [-1.0, 0.0, 0.0, 0.0],
    [0.0, 0.0, 0.0, 1.0],
])
# Same defaults as the pyrender backend: sky background, key and fill light.
_BACKGROUND = (0.85, 0.88, 0.92)
_AMBIENT = (0.25, 0.25, 0.28)
_KEY_LIGHT = ((-2.0, -1.5, -4.0), (1.0, 0.98, 0.95))
_FILL_LIGHT = ((1.5, 1.0, -2.5), (0.42, 0.45, 0.5))
_DEFAULT_COLOR = (0.7, 0.72, 0.75, 1.0)
# Formats SAPIEN's Assimp importer loads directly; others go through GLB.
_DIRECT_FORMATS = ('.obj', '.stl', '.ply', '.glb', '.gltf')
_PROFILED = ('update_render', 'take_picture', 'read_picture', 'convert')


class RenderEngineSapien(GenericRenderEngine):
    """Render backend on the SAPIEN 3 Vulkan renderer.

    Args:
        mode: Render mode; only offscreen rendering is supported.
        shader: SAPIEN camera shader directory, 'default' (PBR and shadows)
            or 'minimal' (unlit, fastest).
        device: Render device, for example 'pci:0000:00:02.0'. Empty selects
            the preferred hardware Vulkan GPU.
    """

    def __init__(
        self,
        mode: RenderMode = RenderMode.OFFSCREEN,
        shader: str = 'default',
        device: str = '',
    ) -> None:
        super().__init__(mode)
        self._shader = shader
        self._device = device
        self._scene: Any = None
        self._render_system: Any = None
        self._link_entities: Dict[str, Dict[str, Any]] = {}
        self._camera_components: Dict[str, Any] = {}
        self._camera_entities: Dict[str, Any] = {}
        self._color_buf: Dict[str, np.ndarray] = {}
        self._depth_buf: Dict[str, np.ndarray] = {}
        self._background = np.array([round(c * 255) for c in _BACKGROUND], dtype=np.uint8)
        self._background_images: Dict[Tuple[int, ...], np.ndarray] = {}
        self._scene_dirty = True
        # Cameras whose stored images show the scene as it is now.
        self._fresh: Set[str] = set()
        self._converted_dir: Optional[str] = None
        self._gpu_info: Optional[Dict[str, str]] = None
        self._profiling: Dict[str, List[float]] = {name: [] for name in _PROFILED}
        # Viewer-only render bodies, hidden while the cameras render.
        self._overlays: List[Any] = []
        self._entity_links: Dict[int, Tuple[str, str]] = {}

    def get_capabilities(self) -> RenderEngineCapabilities:
        """Describe what this backend supports."""
        return RenderEngineCapabilities(
            supports_offscreen=True,
            supports_interactive=True,
            supports_shadows=self._shader != 'minimal',
            supports_semantic_segmentation=False,
            supports_instance_segmentation=False,
            supports_depth=True,
            supports_normals=False,
            headless_backend='vulkan',
        )

    def get_gpu_info(self) -> Dict[str, str]:
        """Report the render device, in the keys the render node prints."""
        if self._gpu_info is None:
            device = str(self._render_system.device) if self._render_system else 'Unknown'
            self._gpu_info = {
                'renderer': device,
                'version': f"SAPIEN {getattr(sapien, '__version__', '?')}",
                'glsl_version': f'shader {self._shader}',
                'vendor': 'SAPIEN',
                'backend': 'vulkan',
            }
        return self._gpu_info

    def get_profiling_stats(self) -> Dict[str, Dict[str, float]]:
        """Return render step timings since the last reset, in ms."""
        stats = {}
        for name, values in self._profiling.items():
            if values:
                arr = np.asarray(values)
                stats[name] = {'mean': float(arr.mean()), 'std': float(arr.std()),
                               'min': float(arr.min()), 'max': float(arr.max()),
                               'count': len(values)}
            else:
                stats[name] = {'mean': 0.0, 'std': 0.0, 'min': 0.0, 'max': 0.0, 'count': 0}
        return stats

    def reset_profiling(self) -> None:
        """Clear the render step timings."""
        for values in self._profiling.values():
            values.clear()

    def start(self) -> bool:
        """Create the SAPIEN render system, scene and default lighting."""
        global sapien
        if self._is_running:
            return True
        if self._mode != RenderMode.OFFSCREEN:
            print('[RenderEngineSapien] Only offscreen rendering is supported')
            return False
        # Enable the RPP Intel ANV Vulkan compatibility layer for this process
        # before SAPIEN initializes Vulkan, without affecting unrelated apps.
        os.environ.setdefault('RPP_ENABLE_ANV_COMPAT_LAYER', '1')
        try:
            import sapien as _sapien
            sapien = _sapien
            sapien.render.set_camera_shader_dir(self._shader)
            sapien.render.set_picture_format('Color', 'r8g8b8a8unorm')
            if self._shader != 'minimal':
                sapien.render.set_picture_format('DepthLinear', 'r32sfloat')
            device = self._device
            if not device:
                from .factory import find_vulkan_hardware_gpu_pci
                device = find_vulkan_hardware_gpu_pci()
            self._render_system = (sapien.render.RenderSystem(device) if device
                                   else sapien.render.RenderSystem())
            self._scene = sapien.Scene([self._render_system])
            self._scene.set_ambient_light(list(_AMBIENT))
            shadows = self._shader != 'minimal'
            self._scene.add_directional_light(list(_KEY_LIGHT[0]), list(_KEY_LIGHT[1]),
                                              shadow=shadows)
            self._scene.add_directional_light(list(_FILL_LIGHT[0]), list(_FILL_LIGHT[1]))
        except Exception as e:
            print(f'[RenderEngineSapien] Failed to start: {e}')
            return False
        self._is_running = True
        print(f'[RenderEngineSapien] Started on {self._render_system.device} '
              f"with shader '{self._shader}'")
        return True

    def stop(self) -> None:
        """Release the scene and the render system."""
        if not self._is_running:
            return
        self._link_entities.clear()
        self._overlays.clear()
        self._entity_links.clear()
        self._camera_components.clear()
        self._camera_entities.clear()
        self._scene = None
        self._render_system = None
        self._bodies.clear()
        self._cameras.clear()
        self._is_running = False
        print('[RenderEngineSapien] Stopped')

    def add_body(
        self,
        name: str,
        urdf_path: str,
        position: Tuple[float, float, float] = (0, 0, 0),
        orientation: Tuple[float, float, float, float] = (0, 0, 0, 1),
    ) -> bool:
        """Register a body; its links come from link state mesh resources."""
        if not self._is_running:
            print('[RenderEngineSapien] Engine not started')
            return False
        if name in self._bodies:
            print(f"[RenderEngineSapien] Body '{name}' already exists")
            return False
        self._bodies[name] = RenderBody(name=name, urdf_path=urdf_path or '')
        self._link_entities[name] = {}
        print(f"[RenderEngineSapien] Registered body '{name}' (meshes loaded from state)")
        return True

    def remove_body(self, name: str) -> bool:
        """Remove a body and all its links from the scene."""
        if name not in self._bodies:
            return False
        for entity in self._link_entities.pop(name, {}).values():
            self._scene.remove_entity(entity)
        self._entity_links = {}
        del self._bodies[name]
        self._scene_dirty = True
        return True

    def update_link_poses(self, body_name: str, link_states: List[LinkState]) -> None:
        """Create missing links from mesh resources and set all link poses."""
        links = self._link_entities.get(body_name)
        if links is None:
            return
        for state in link_states:
            entity = links.get(state.name)
            if entity is None and state.mesh_resource:
                entity = self._create_link(body_name, state)
            if entity is None:
                continue
            qx, qy, qz, qw = state.orientation
            entity.set_pose(sapien.Pose(list(state.position), [qw, qx, qy, qz]))
        self._scene_dirty = True

    def _create_link(self, body_name: str, state: LinkState) -> Any:
        """Create the entity of one link; None when its mesh fails to load."""
        material = None
        if state.material_color is not None:
            material = sapien.render.RenderMaterial(base_color=list(state.material_color),
                                                    roughness=0.55)
        shape = self._load_shape(state, material)
        if shape is None:
            return None
        shape.set_local_pose(sapien.Pose(pose_to_matrix(state.visual_offset_position,
                                                        state.visual_offset_orientation)))
        body = sapien.render.RenderBodyComponent()
        body.attach(shape)
        entity = sapien.Entity()
        entity.set_name(f'{body_name}/{state.name}')
        entity.add_component(body)
        self._scene.add_entity(entity)
        self._link_entities[body_name][state.name] = entity
        print(f'[RenderEngineSapien] + {body_name}/{state.name}: {state.mesh_resource}')
        return entity

    def _load_shape(self, state: LinkState, material: Any) -> Any:
        """Build the render shape of a link from a primitive or a mesh file."""
        if is_primitive_mesh(state.mesh_resource):
            prim_type, _ = parse_primitive_type(state.mesh_resource)
            mesh = create_primitive_mesh(prim_type, state.scale)
            if mesh is None:
                return None
            mesh.apply_scale(state.scale)
            return sapien.render.RenderShapeTriangleMesh(
                np.asarray(mesh.vertices, dtype=np.float32),
                np.asarray(mesh.faces, dtype=np.uint32),
                np.asarray(mesh.vertex_normals, dtype=np.float32),
                np.zeros((len(mesh.vertices), 2), dtype=np.float32),
                material or sapien.render.RenderMaterial(base_color=list(_DEFAULT_COLOR)),
            )
        path = resolve_package_path(state.mesh_resource)
        if not path or not os.path.exists(path):
            print(f"[RenderEngineSapien] Mesh not found: '{state.mesh_resource}'")
            return None
        if not path.lower().endswith(_DIRECT_FORMATS):
            path = self._convert_mesh(path)
            if path is None:
                return None
        try:
            if material is not None:
                return sapien.render.RenderShapeTriangleMesh(path, list(state.scale), material)
            return sapien.render.RenderShapeTriangleMesh(path, list(state.scale))
        except Exception as e:
            print(f"[RenderEngineSapien] Failed to load mesh '{path}': {e}")
            return None

    def _convert_mesh(self, path: str) -> Optional[str]:
        """Convert a mesh to GLB through the shared loader.

        Collada files go through the loader that applies their unit scale, as
        the pyrender backend does. The GLB copy is cached per source file.
        """
        if self._converted_dir is None:
            self._converted_dir = tempfile.mkdtemp(prefix='psv_sapien_meshes_')
        key = hashlib.sha1(
            os.path.abspath(path).encode(), usedforsecurity=False
        ).hexdigest()[:16]
        target = os.path.join(self._converted_dir, f'{key}.glb')
        if os.path.exists(target):
            return target
        meshes = load_mesh_with_textures(path, cache=self._mesh_cache)
        if not meshes:
            print(f"[RenderEngineSapien] Failed to convert mesh '{path}'")
            return None
        import trimesh
        trimesh.Scene(meshes).export(target, file_type='glb')
        return target

    def add_camera(
        self,
        name: str,
        frame_id: str,
        intrinsics: CameraIntrinsics,
        pose: Optional[np.ndarray] = None,
    ) -> bool:
        """Add a camera. The pose is camera-to-world in OpenGL convention."""
        if not self._is_running:
            return False
        if name in self._cameras:
            print(f"[RenderEngineSapien] Camera '{name}' already exists")
            return False
        camera = sapien.render.RenderCameraComponent(intrinsics.width, intrinsics.height)
        camera.set_perspective_parameters(intrinsics.near, intrinsics.far, intrinsics.fx,
                                          intrinsics.fy, intrinsics.cx, intrinsics.cy, 0.0)
        entity = sapien.Entity()
        entity.set_name(f'camera/{name}')
        entity.add_component(camera)
        camera_pose = np.array(pose if pose is not None else np.eye(4), copy=True)
        entity.set_pose(sapien.Pose(camera_pose @ _GL_TO_SAPIEN))
        self._scene.add_entity(entity)
        self._camera_components[name] = camera
        self._camera_entities[name] = entity
        self._cameras[name] = RenderCamera(name=name, frame_id=frame_id,
                                           intrinsics=intrinsics, pose=camera_pose)
        self._scene_dirty = True
        print(f"[RenderEngineSapien] Added camera '{name}' "
              f'({intrinsics.width}x{intrinsics.height})')
        return True

    def remove_camera(self, name: str) -> bool:
        """Remove a camera from the scene."""
        if name not in self._cameras:
            return False
        self._scene.remove_entity(self._camera_entities.pop(name))
        self._camera_components.pop(name, None)
        self._color_buf.pop(name, None)
        self._depth_buf.pop(name, None)
        self._fresh.discard(name)
        del self._cameras[name]
        return True

    def update_camera_pose(self, name: str, pose: np.ndarray) -> None:
        """Set a camera pose, camera-to-world in OpenGL convention.

        An unchanged pose is ignored, so a static camera keeps its last frame
        while the scene is unchanged.
        """
        entity = self._camera_entities.get(name)
        if entity is None or np.array_equal(pose, self._cameras[name].pose):
            return
        entity.set_pose(sapien.Pose(pose @ _GL_TO_SAPIEN))
        self._cameras[name].pose = np.array(pose, copy=True)
        self._scene_dirty = True

    def render_camera(self, name: str) -> Tuple[Optional[np.ndarray], Optional[np.ndarray]]:
        """Render a camera.

        Returns:
            Tuple of (color_image, depth_image): HxWx3 uint8 RGB and HxW
            float32 depth in metres, 0 where nothing is hit. Returns
            (None, None) for an unknown camera.
        """
        return self.render_cameras([name]).get(name, (None, None))

    def render_cameras(
        self, names: List[str],
    ) -> Dict[str, Tuple[Optional[np.ndarray], Optional[np.ndarray]]]:
        """Render several cameras from one simulation state.

        The scene is uploaded once and the cameras are rendered on the GPU
        together. The readback and conversion of the cameras run in parallel
        threads when the driver copy is available. A camera whose images
        already show the unchanged scene returns them without rendering or
        reading back again.
        """
        results: Dict[str, Tuple[Optional[np.ndarray], Optional[np.ndarray]]] = {
            name: (None, None) for name in names}
        known = [name for name in names if name in self._camera_components]
        if not known:
            return results
        if self._scene_dirty:
            self._fresh.clear()
        stale = [name for name in known if name not in self._fresh]
        if stale:
            try:
                self._take_pictures(stale)
                for name in stale:
                    self._read_camera(name)
            except Exception as e:
                print(f'[RenderEngineSapien] Render failed: {e}')
                return results
            self._fresh.update(stale)
        for name in known:
            results[name] = (self._cameras[name].color_image, self._cameras[name].depth_image)
        return results

    def _take_pictures(self, names: List[str]) -> None:
        """Upload the scene and render the cameras, with the viewer overlays hidden."""
        clock = time.perf_counter
        shown = [overlay.visibility for overlay in self._overlays]
        for overlay in self._overlays:
            overlay.visibility = 0.0
        try:
            t0 = clock()
            self._scene.update_render()
            t1 = clock()
            for name in names:
                self._camera_components[name].take_picture()
            t2 = clock()
        finally:
            for overlay, visibility in zip(self._overlays, shown):
                overlay.visibility = visibility
        self._scene_dirty = False
        self._profiling['update_render'].append((t1 - t0) * 1000.0)
        self._profiling['take_picture'].append((t2 - t1) * 1000.0)

    # ── Interactive viewer ────────────────────────────────────────────

    @property
    def scene(self) -> Any:
        """Return the SAPIEN scene shared by the cameras and the viewer."""
        return self._scene

    def register_overlay(self, body: Any) -> None:
        """Mark a render body as viewer-only, so the cameras never see it."""
        if body not in self._overlays:
            self._overlays.append(body)

    def unregister_overlay(self, body: Any) -> None:
        """Forget a viewer-only render body."""
        if body in self._overlays:
            self._overlays.remove(body)

    def link_at(self, entity_id: int) -> Optional[Tuple[str, str]]:
        """(body, link) of a scene entity id, as the Segmentation picture reports it."""
        if entity_id not in self._entity_links:
            self._entity_links = {
                entity.per_scene_id: (body, link)
                for body, links in self._link_entities.items()
                for link, entity in links.items()
            }
        return self._entity_links.get(entity_id)

    def last_color_image(self, name: str) -> Optional[np.ndarray]:
        """The color image the camera rendered last, without rendering again."""
        camera = self._cameras.get(name)
        return None if camera is None else camera.color_image

    def create_viewer(self, **options: Any) -> Optional[Any]:
        """Open a SAPIEN window on the camera scene; see ``SapienViewer``."""
        if not self._is_running:
            return None
        from psv_core.viewer.sapien_viewer import SapienViewer
        return SapienViewer(self, **options)

    def _read_camera(self, name: str) -> Tuple[np.ndarray, np.ndarray]:
        """Read back one rendered camera and convert it to the output formats."""
        camera = self._camera_components[name]
        clock = time.perf_counter
        t0 = clock()
        rgba, depth_raw = self._fetch(camera)
        t1 = clock()
        color, depth = self._output_buffers(name, rgba.shape[0], rgba.shape[1])
        cv2.cvtColor(rgba, cv2.COLOR_RGBA2RGB, dst=color)
        alpha = cv2.extractChannel(rgba, 3)
        cv2.copyTo(self._background_image(color.shape), cv2.compare(alpha, 0, cv2.CMP_EQ),
                   color)
        if self._shader == 'minimal':
            np.multiply(depth_raw, -0.001, out=depth, casting='unsafe')
        else:
            np.negative(depth_raw, out=depth)
        t2 = clock()
        self._profiling['read_picture'].append((t1 - t0) * 1000.0)
        self._profiling['convert'].append((t2 - t1) * 1000.0)
        self._cameras[name].color_image = color
        self._cameras[name].depth_image = depth
        return color, depth

    def _fetch(self, camera: Any) -> Tuple[np.ndarray, np.ndarray]:
        """Return the color and raw depth pictures of a camera in host memory."""
        rgba = camera.get_picture('Color')
        if self._shader == 'minimal':
            depth = camera.get_picture('PositionSegmentation')[..., 2]
        else:
            depth = camera.get_picture('DepthLinear')
        return rgba, depth

    def _output_buffers(
        self, name: str, height: int, width: int,
    ) -> Tuple[np.ndarray, np.ndarray]:
        """Return the reused color and depth arrays of a camera."""
        color = self._color_buf.get(name)
        if color is None or color.shape[:2] != (height, width):
            color = np.empty((height, width, 3), dtype=np.uint8)
            self._color_buf[name] = color
            self._depth_buf[name] = np.empty((height, width), dtype=np.float32)
        return color, self._depth_buf[name]

    def _background_image(self, shape: Tuple[int, ...]) -> np.ndarray:
        """Return a full image of the background color, reused per size."""
        image = self._background_images.get(shape)
        if image is None:
            image = np.empty(shape, dtype=np.uint8)
            image[:] = self._background
            self._background_images[shape] = image
        return image

    def get_camera_images(
        self, name: str,
    ) -> Tuple[Optional[np.ndarray], Optional[np.ndarray], Optional[np.ndarray]]:
        """Return the last rendered images of a camera, without rendering."""
        camera = self._cameras.get(name)
        if camera is None:
            return (None, None, None)
        return (camera.color_image, camera.depth_image, camera.semantic_image)

    def set_background_color(self, color: Tuple[float, float, float]) -> None:
        """Set the color written where no geometry is hit."""
        self._background = np.array([round(c * 255) for c in color], dtype=np.uint8)
        self._background_images.clear()
