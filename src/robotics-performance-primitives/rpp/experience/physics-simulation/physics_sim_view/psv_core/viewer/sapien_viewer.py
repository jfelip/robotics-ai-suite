# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""SAPIEN window on the render engine's scene, with orbit camera, drags and overlays.

The window renders the scene the simulated cameras render. Every overlay is a
render body registered with the engine, which hides it while the cameras take
their pictures, so overlays never reach the published images.
"""

import os
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np
from psv_core.collision_geometry import parse_collision_geometry
from psv_core.viewer.hud import hud_lines
from psv_core.viewer.interaction import InputSnapshot, Interaction, Mode, PickResult
from psv_core.viewer.camera_view import next_view, panel_placement
from psv_core.viewer.labels import camera_label_lines, label_size, render_label
from psv_core.viewer.orbit_camera import OrbitCamera
from psv_core.viewer.overlays import (camera_color, contact_arrows, ContactStyle,
                                      FRUSTUM_X_RGBA, FRUSTUM_Y_RGBA, frustum_edge_axes,
                                      frustum_segments, rotation_x_to, unit_arrow_mesh,
                                      unit_segment_mesh)
from psv_core.viewer.scene_data import CameraOverlay, LinkPose, ViewerSceneData
from psv_core.viewer.x11_keys import ControlKeys
import sapien
import trimesh

_KEYS = ('f', 'c', 'w', 'esc', 'tab')
_HUD_LINES = 7
_HUD_RECT = (10, 10, 340, 175)
_PANEL_RECT = (10, 195, 340, 290)
_COLLISION_RGBA = (0.1, 0.95, 0.45, 1.0)
_COLLISION_VISIBILITY = 0.45
_DRAG_RGBA = (1.0, 0.85, 0.1, 1.0)
# Cross-section scale of the unit arrow: shaft radius 2 mm, head radius 5 mm.
_ARROW_WIDTH = 0.05
_DRAG_ARROW_WIDTH = 0.1
_FRUSTUM_DEPTH = 0.12        # m
_FRUSTUM_LINE = 0.004        # m
_CORNER_RADIUS = 0.006       # m, the sphere at image pixel (0, 0)
_CORNER_RGBA = (1.0, 1.0, 1.0, 1.0)
_LABEL_PIXELS = 60           # label height on screen
# Multisample anti-aliasing of the window; the offscreen cameras are not affected.
_MSAA_SAMPLES = 4
_LABEL_PERIOD = 1.0          # s between label text updates
_LABEL_FORMAT = 'R8G8B8A8Unorm'
_NO_IMAGE = 'no image yet'


def _pose(position: Sequence[float], rotation: Optional[np.ndarray] = None) -> Any:
    matrix = np.eye(4)
    matrix[:3, 3] = position
    if rotation is not None:
        matrix[:3, :3] = rotation
    return sapien.Pose(matrix)


def _link_pose(pose: LinkPose) -> Any:
    position, (qx, qy, qz, qw) = pose
    return sapien.Pose(list(position), [qw, qx, qy, qz])


def _mesh_shape(mesh: trimesh.Trimesh, material: Any) -> Any:
    vertices = np.asarray(mesh.vertices, dtype=np.float32)
    return sapien.render.RenderShapeTriangleMesh(
        vertices, np.asarray(mesh.faces, dtype=np.uint32),
        np.asarray(mesh.vertex_normals, dtype=np.float32),
        np.zeros((len(vertices), 2), dtype=np.float32), material)


def _label_quad(aspect: float, material: Any) -> Any:
    """Unit-height quad in the y-z plane facing -x, bottom edge centred on the origin."""
    half = aspect / 2.0
    vertices = np.array([[0, half, 1], [0, -half, 1], [0, -half, 0], [0, half, 0]], np.float32)
    triangles = np.array([[0, 2, 1], [0, 3, 2], [0, 1, 2], [0, 2, 3]], np.uint32)
    normals = np.tile(np.array([[-1.0, 0.0, 0.0]], np.float32), (4, 1))
    uvs = np.array([[0, 0], [1, 0], [1, 1], [0, 1]], np.float32)
    return sapien.render.RenderShapeTriangleMesh(vertices, triangles, normals, uvs, material)


class _Overlay:
    """A viewer-only entity with one render body.

    A pickable overlay keeps its render id, so the Segmentation picture reports it.
    """

    def __init__(self, viewer: 'SapienViewer', name: str, shapes: List[Any],
                 pickable: bool = True) -> None:
        self.body = sapien.render.RenderBodyComponent()
        for shape in shapes:
            self.body.attach(shape)
        if not pickable:
            self.body.disable_render_id()
        self.body.visibility = 0.0
        self.shapes = shapes
        self.entity = sapien.Entity()
        self.entity.set_name(f'overlay/{name}')
        self.entity.add_component(self.body)
        viewer.engine.scene.add_entity(self.entity)
        viewer.engine.register_overlay(self.body)

    def show(self, visibility: float = 1.0) -> None:
        self.body.visibility = visibility

    def hide(self) -> None:
        self.body.visibility = 0.0


class _Stretched(_Overlay):
    """Unit mesh along +x (an arrow or a segment), stretched from a point along a direction."""

    def __init__(self, viewer: 'SapienViewer', name: str, rgba: Sequence[float],
                 mesh_arrays: Tuple[np.ndarray, np.ndarray]) -> None:
        self.material = sapien.render.RenderMaterial(base_color=list(rgba), roughness=0.6)
        mesh = trimesh.Trimesh(*mesh_arrays, process=False)
        super().__init__(viewer, name, [_mesh_shape(mesh, self.material)], pickable=False)

    def place(self, start: np.ndarray, direction: np.ndarray, length: float,
              width: float, rgba: Optional[Sequence[float]] = None) -> None:
        self.entity.set_pose(_pose(start, rotation_x_to(direction)))
        # Shapes cannot be rescaled once attached; their render node can.
        self.body._internal_node.set_scale([length, width, width])
        if rgba is not None:
            self.material.set_base_color(list(rgba))
        self.show()

    def span(self, start: np.ndarray, end: np.ndarray, width: float,
             rgba: Optional[Sequence[float]] = None) -> None:
        offset = np.asarray(end, dtype=float) - start
        length = float(np.linalg.norm(offset))
        if length < 1e-6:
            self.hide()
            return
        self.place(start, offset / length, length, width, rgba)


def _camera_label(camera: CameraOverlay, rate: Optional[float]) -> List[str]:
    """Label lines of a camera overlay at a publish rate."""
    return camera_label_lines(camera.name, camera.frame_id, rate,
                              f'{camera.width}x{camera.height}', camera.encoding,
                              camera.topic)


class _Label(_Overlay):
    """Text tag on a quad that faces the viewer, at a constant size on screen."""

    def __init__(self, viewer: 'SapienViewer', name: str, size: Tuple[int, int],
                 accent: Sequence[float]) -> None:
        self.size = size
        self.accent = accent
        self.lines: Optional[List[str]] = None
        self.updated = 0.0
        self.texture = sapien.render.RenderTexture2D(
            np.zeros((size[1], size[0], 4), dtype=np.uint8), _LABEL_FORMAT)
        material = sapien.render.RenderMaterial(base_color=[1.0, 1.0, 1.0, 1.0],
                                                emission=[1.0, 1.0, 1.0, 1.0])
        material.set_base_color_texture(self.texture)
        material.set_emission_texture(self.texture)
        super().__init__(viewer, name, [_label_quad(size[0] / size[1], material)],
                         pickable=False)

    def set_text(self, lines: List[str], now: float) -> None:
        if lines == self.lines or (self.lines is not None and now - self.updated < _LABEL_PERIOD):
            return
        self.texture.upload(render_label(lines, self.size, self.accent))
        self.lines = lines
        self.updated = now

    def place(self, position: np.ndarray, rotation: np.ndarray, height: float) -> None:
        self.entity.set_pose(_pose(position, rotation))
        self.body._internal_node.set_scale([height, height, height])
        self.show()


class _CameraMarker:
    """Frustum edges, pixel (0, 0) sphere and label of one simulated camera."""

    def __init__(self, viewer: 'SapienViewer', camera: CameraOverlay, index: int) -> None:
        self.color = camera_color(index)
        self.edges = [_Stretched(viewer, f'camera/{camera.name}/edge_{i}', self.color,
                                 viewer.segment_mesh) for i in range(8)]
        corner_material = sapien.render.RenderMaterial(base_color=list(_CORNER_RGBA),
                                                       emission=list(_CORNER_RGBA))
        self.corner = _Overlay(viewer, f'camera/{camera.name}/corner',
                               [_mesh_shape(trimesh.creation.icosphere(subdivisions=2,
                                                                       radius=1.0),
                                            corner_material)], pickable=False)
        size = label_size(_camera_label(camera, 999.9))
        self.label = _Label(viewer, f'camera/{camera.name}/label', size, self.color)
        self.pose: Optional[np.ndarray] = None  # pose the edges were placed at
        self.points: List[np.ndarray] = []      # apex and image corners, world frame
        self.visible = False

    def hide(self) -> None:
        if self.visible:
            for edge in self.edges:
                edge.hide()
            self.corner.hide()
            self.label.hide()
        self.visible = False
        self.pose = None


class _ImagePanel(_Overlay):
    """Quad that shows a camera image, facing the viewer. The texture is uploaded per new image."""

    def __init__(self, viewer: 'SapienViewer', name: str, size: Tuple[int, int]) -> None:
        self.size = size
        self.serial: Optional[int] = None
        self.buffer = np.zeros((size[1], size[0], 4), dtype=np.uint8)
        self.buffer[..., 3] = 255
        self.texture = sapien.render.RenderTexture2D(self.buffer.copy(), _LABEL_FORMAT)
        material = sapien.render.RenderMaterial(base_color=[1.0, 1.0, 1.0, 1.0],
                                                emission=[1.0, 1.0, 1.0, 1.0])
        material.set_base_color_texture(self.texture)
        material.set_emission_texture(self.texture)
        super().__init__(viewer, name, [_label_quad(size[0] / size[1], material)],
                         pickable=False)

    def set_image(self, image: np.ndarray, serial: int) -> None:
        if serial == self.serial:
            return
        cv2.cvtColor(image, cv2.COLOR_RGB2RGBA, dst=self.buffer)
        self.texture.upload(self.buffer)
        self.serial = serial

    def place(self, origin: np.ndarray, rotation: np.ndarray, height: float) -> None:
        self.entity.set_pose(_pose(origin, rotation))
        self.body._internal_node.set_scale([height, height, height])
        self.show()


class _ViewPanel:
    """Image of one camera, with its tag above it, shown in the lower right of the window."""

    def __init__(self, viewer: 'SapienViewer', camera: CameraOverlay, index: int,
                 size: Tuple[int, int]) -> None:
        self.size = size
        self.image = _ImagePanel(viewer, f'view/{camera.name}/image', size)
        color = camera_color(index)
        caption_size = label_size(_camera_label(camera, 999.9) + [_NO_IMAGE])
        self.caption = _Label(viewer, f'view/{camera.name}/caption', caption_size, color)

    def hide(self) -> None:
        self.image.hide()
        self.caption.hide()


class SapienViewer:
    """Interactive SAPIEN window on a ``RenderEngineSapien`` scene.

    Args:
        engine: The running SAPIEN render engine.
        width: Window width in pixels.
        height: Window height in pixels.
        fovy: Vertical field of view [rad].
        eye: Initial camera position [m].
        target: Initial focus point [m].
        show_contacts: Contact overlay on at start.
        show_collisions: Collision-mesh overlay on at start.
        show_cameras: Camera overlay on at start.
    """

    def __init__(self, engine: Any, width: int = 1280, height: int = 720, fovy: float = 1.0,
                 eye: Sequence[float] = (1.8, -1.2, 1.3),
                 target: Sequence[float] = (0.0, 0.0, 0.3),
                 show_contacts: bool = False, show_collisions: bool = False,
                 show_cameras: bool = False) -> None:
        self.engine = engine
        self.closed = False
        sapien.render.set_msaa(_MSAA_SAMPLES)
        self.window = sapien.render.RenderWindow(width, height,
                                                 sapien.render.get_viewer_shader_dir())
        self.window.set_scene(engine.scene)
        self.fovy = fovy
        self.window.set_camera_parameters(0.01, 50.0, fovy)
        self.camera = OrbitCamera()
        self.camera.look_at(eye, target)
        # Either Control key starts a drag; SAPIEN's flag only sees the right one.
        self._control_keys = ControlKeys(os.environ.get('DISPLAY', ''))
        self.interaction = Interaction(self.camera, self, self._lookup_link_pose,
                                       self._is_draggable, fovy)
        self.interaction.show_contacts = show_contacts
        self.interaction.show_collisions = show_collisions
        self.interaction.show_cameras = show_cameras

        # Panel settings, bound to the window widgets.
        self.contacts_selected_only = False
        self.contact_mm_per_newton = 10.0
        self.stiffness_scale = 1.0

        self.arrow_mesh = unit_arrow_mesh()
        self.segment_mesh = unit_segment_mesh()
        self.contact_style = ContactStyle()
        self._contact_arrows: List[_Stretched] = []
        self._drag_arrow = _Stretched(self, 'drag', _DRAG_RGBA, self.arrow_mesh)
        self._camera_markers: Dict[str, _CameraMarker] = {}
        self._marker_view: Optional[np.ndarray] = None
        self._collision_shapes: Dict[str, Dict[str, List[dict]]] = {}
        self._collision_overlays: Dict[Tuple[str, str], _Overlay] = {}
        self._overlay_links: Dict[int, Tuple[str, str]] = {}
        self._data = ViewerSceneData()
        self._keys_down = {key: False for key in _KEYS}
        self._tab_pressed = False
        self._view_name: Optional[str] = None  # camera whose image is shown, if any
        self._view_panels: Dict[str, '_ViewPanel'] = {}
        self._hud_text = [''] * _HUD_LINES
        self._ui = self._build_ui()
        self._last_frame: Optional[float] = None
        self.fps: Optional[float] = None

    # ── Picking ───────────────────────────────────────────────────────

    def pick(self, x: float, y: float) -> Optional[PickResult]:
        """Pick the body link and world point under a window pixel."""
        width, height = self.window.size
        if not (0 <= x < width and 0 <= y < height):
            return None
        tw, th = self.window.get_picture_size('Segmentation')
        px, py = int(x * tw / width), int(y * th / height)
        entity_id = int(self.window.get_picture_pixel('Segmentation', px, py)[1])
        link = self.engine.link_at(entity_id) or self._overlay_links.get(entity_id)
        if link is None:
            return None
        position = self.window.get_picture_pixel('Position', px, py)
        point = self.window.get_camera_model_matrix() @ np.array(
            [position[0], position[1], position[2], 1.0])
        return PickResult(body=link[0], link=link[1], point=np.asarray(point[:3], dtype=float))

    def _lookup_link_pose(self, body: str, link: str) -> Optional[LinkPose]:
        return self._data.link_poses.get((body, link))

    def _is_draggable(self, body: str) -> bool:
        return body not in self._data.static_bodies

    # ── Frame ─────────────────────────────────────────────────────────

    @property
    def drag(self):
        """Return the active drag of the interaction, or None."""
        return self.interaction.drag

    @property
    def show_cameras(self) -> bool:
        """Return whether the camera overlay is on."""
        return self.interaction.show_cameras

    @property
    def view_name(self) -> Optional[str]:
        """Return the camera shown in the view panel, or None."""
        return self._view_name

    def frame(self, data: ViewerSceneData) -> None:
        """Handle input, update the overlays and draw one frame."""
        if self.closed:
            return
        if self.window.should_close:
            self.close()
            return
        self._data = data
        self._update_fps()
        self.interaction.update(self._read_input())
        if self._tab_pressed:
            self._view_name = next_view(self._view_name, sorted(self._data.cameras))
        self.window.set_camera_pose(sapien.Pose(self.camera.pose_matrix()))
        self._update_contacts()
        self._update_collisions()
        self._update_cameras()
        self._update_view()
        self._update_drag_arrow()
        self._update_hud()
        self.window.update_render()
        self.window.render('Color', self._ui)

    def close(self) -> None:
        """Hide the window; the render engine and its cameras keep running."""
        if self.closed:
            return
        self.closed = True
        self.interaction.drag = None
        self.window.hide()

    def _update_fps(self) -> None:
        now = time.perf_counter()
        if self._last_frame is not None:
            rate = 1.0 / max(now - self._last_frame, 1e-6)
            self.fps = rate if self.fps is None else 0.9 * self.fps + 0.1 * rate
        self._last_frame = now

    def _read_input(self) -> InputSnapshot:
        window = self.window
        pressed = set()
        for key in _KEYS:
            down = window.key_down(key)
            if down and not self._keys_down[key]:
                pressed.add(key)
            self._keys_down[key] = down
        self._tab_pressed = 'tab' in pressed
        mouse = tuple(window.mouse_position)
        over_ui = any(x <= mouse[0] <= x + w and y <= mouse[1] <= y + h
                      for x, y, w, h in (_HUD_RECT, _PANEL_RECT))
        wheel_x, wheel_y = window.mouse_wheel_delta
        # Over the panels the mouse belongs to the widgets, unless a drag is already going.
        buttons = not over_ui or self.interaction.mode != Mode.IDLE
        return InputSnapshot(
            mouse=mouse,
            delta=tuple(window.mouse_delta),
            wheel=0.0 if over_ui else (wheel_y if wheel_y else wheel_x),
            left=window.mouse_down(0) and buttons,
            right=window.mouse_down(1) and buttons,
            middle=window.mouse_down(2) and buttons,
            ctrl=bool(window.ctrl) or self._control_keys.control_down(),
            shift=window.shift,
            pressed_keys=pressed,
            size=tuple(window.size),
        )

    # ── Overlays ──────────────────────────────────────────────────────

    def _update_contacts(self) -> None:
        arrows = []
        if self.interaction.show_contacts:
            self.contact_style.metres_per_newton = self.contact_mm_per_newton / 1000.0
            body = self.interaction.selected_body if self.contacts_selected_only else None
            arrows = contact_arrows(self._data.contacts, self.contact_style, body)
        while len(self._contact_arrows) < len(arrows):
            self._contact_arrows.append(_Stretched(
                self, f'contact_{len(self._contact_arrows)}', (0, 1, 0, 1), self.arrow_mesh))
        for overlay, arrow in zip(self._contact_arrows, arrows):
            overlay.place(arrow.point, arrow.direction, arrow.length, _ARROW_WIDTH, arrow.color)
        for overlay in self._contact_arrows[len(arrows):]:
            overlay.hide()

    def _update_collisions(self) -> None:
        show = self.interaction.show_collisions
        if show:
            for body, urdf in self._data.urdf_paths.items():
                if body not in self._collision_shapes:
                    self._collision_shapes[body] = parse_collision_geometry(urdf)
                    self._create_collision_overlays(body)
        for (body, link), overlay in self._collision_overlays.items():
            pose = self._data.link_poses.get((body, link))
            if show and pose is not None:
                overlay.entity.set_pose(_link_pose(pose))
                overlay.show(_COLLISION_VISIBILITY)
            else:
                overlay.hide()

    def _create_collision_overlays(self, body: str) -> None:
        material = sapien.render.RenderMaterial(base_color=list(_COLLISION_RGBA), roughness=0.9)
        for link, entries in self._collision_shapes[body].items():
            shapes = []
            for entry in entries:
                shape = _mesh_shape(entry['mesh'], material)
                shape.set_local_pose(sapien.Pose(entry['offset_T']))
                shapes.append(shape)
            overlay = _Overlay(self, f'collision/{body}/{link}', shapes)
            self._collision_overlays[(body, link)] = overlay
            self._overlay_links[overlay.entity.per_scene_id] = (body, link)

    def _update_cameras(self) -> None:
        show = self.interaction.show_cameras
        cameras = self._data.cameras if show else {}
        for index, (name, camera) in enumerate(sorted(cameras.items())):
            if name not in self._camera_markers:
                self._camera_markers[name] = _CameraMarker(self, camera, index)
        now = time.perf_counter()
        view = self.camera.pose_matrix()
        view_moved = self._marker_view is None or not np.array_equal(view, self._marker_view)
        self._marker_view = view
        pixel_metres = 2.0 * np.tan(self.fovy / 2.0) / max(self.window.size[1], 1)
        # Only what moved is placed again: most cameras and the view are still.
        for name, marker in self._camera_markers.items():
            camera = cameras.get(name)
            if camera is None or camera.pose is None:
                marker.hide()
                continue
            moved = marker.pose is None or not np.array_equal(marker.pose, camera.pose)
            if moved:
                segments = frustum_segments(
                    camera.pose, camera.width, camera.height, camera.fx, camera.fy,
                    camera.cx, camera.cy, _FRUSTUM_DEPTH)
                for edge, axis, (start, end) in zip(marker.edges, frustum_edge_axes(),
                                                    segments):
                    rgba = {'x': FRUSTUM_X_RGBA, 'y': FRUSTUM_Y_RGBA}.get(axis, marker.color)
                    edge.span(start, end, _FRUSTUM_LINE, rgba)
                marker.corner.body._internal_node.set_scale([_CORNER_RADIUS] * 3)
                marker.corner.entity.set_pose(_pose(segments[0][1]))
                marker.corner.show()
                marker.points = [np.asarray(camera.pose[:3, 3], dtype=float)]
                marker.points += [end for _, end in segments[:4]]
                marker.pose = np.array(camera.pose, copy=True)
            if moved or view_moved or not marker.visible:
                apex = camera.pose[:3, 3]
                height = (_LABEL_PIXELS * pixel_metres
                          * float(np.linalg.norm(apex - view[:3, 3])))
                up = view[:3, 2]  # screen up in the view frame
                top = max(marker.points, key=lambda point: float(point @ up))
                marker.label.place(top + 0.3 * height * up, view[:3, :3], height)
            marker.label.set_text(_camera_label(camera, camera.rate), now)
            marker.visible = True

    def _update_view(self) -> None:
        """Show the last image of the selected camera, if one is selected."""
        camera = self._data.cameras.get(self._view_name) if self._view_name else None
        for name, panel in self._view_panels.items():
            if camera is None or name != self._view_name:
                panel.hide()
        if camera is None:
            return
        index = sorted(self._data.cameras).index(self._view_name)
        image = camera.image
        size = (image.shape[1], image.shape[0]) if image is not None else (
            camera.width, camera.height)
        panel = self._view_panels.get(self._view_name)
        if panel is None or panel.size != size:
            panel = self._view_panels[self._view_name] = _ViewPanel(self, camera, index, size)
        view = self.camera.pose_matrix()
        placed = panel_placement(view, tuple(self.window.size), self.fovy, size[0] / size[1])
        pixel_metres = 2.0 * np.tan(self.fovy / 2.0) / max(self.window.size[1], 1)
        distance = float(np.linalg.norm(placed.center - view[:3, 3]))
        if image is not None:
            panel.image.set_image(image, camera.serial)
            panel.image.place(placed.center - placed.up * placed.height / 2.0,
                              view[:3, :3], placed.height)
        else:
            panel.image.hide()
        caption_height = _LABEL_PIXELS * pixel_metres * distance
        top = placed.center + placed.up * placed.height / 2.0
        lines = _camera_label(camera, camera.rate)
        if image is None:
            lines = lines + [_NO_IMAGE]
        panel.caption.set_text(lines, time.perf_counter())
        panel.caption.place(top + 0.3 * caption_height * placed.up, view[:3, :3], caption_height)

    def _update_drag_arrow(self) -> None:
        start = self.interaction.anchor_world()
        drag = self.interaction.drag
        if start is None or drag is None:
            self._drag_arrow.hide()
            return
        offset = drag.target - start
        length = float(np.linalg.norm(offset))
        if length < 1e-3:
            self._drag_arrow.hide()
            return
        self._drag_arrow.place(start, offset / length, length, _DRAG_ARROW_WIDTH)

    # ── Display ───────────────────────────────────────────────────────

    def _build_ui(self) -> List[Any]:
        ui = sapien.internal_renderer
        hud = ui.UIWindow().Label('Simulation').Pos(*_HUD_RECT[:2]).Size(*_HUD_RECT[2:])
        for i in range(_HUD_LINES):
            hud.append(ui.UIDisplayText().Bind(lambda i=i: self._hud_text[i]))
        panel = ui.UIWindow().Label('Viewer').Pos(*_PANEL_RECT[:2]).Size(*_PANEL_RECT[2:])
        panel.append(
            ui.UICheckbox().Label('Cameras (C)').Bind(self.interaction, 'show_cameras'),
            ui.UICheckbox().Label('Contacts (W)').Bind(self.interaction, 'show_contacts'),
            ui.UICheckbox().Label('Collision meshes (W)').Bind(
                self.interaction, 'show_collisions'),
            ui.UICheckbox().Label('Contacts of the selected body only').Bind(
                self, 'contacts_selected_only'),
            ui.UISliderFloat().Label('Contact mm per N').Min(1.0).Max(50.0).Bind(
                self, 'contact_mm_per_newton'),
            ui.UISliderFloat().Label('Drag stiffness').Min(0.1).Max(5.0).Bind(
                self, 'stiffness_scale'),
            ui.UIDisplayText().Text('Left drag: orbit    Right/middle drag: pan'),
            ui.UIDisplayText().Text('Scroll: zoom    F: focus on the point under the cursor'),
            ui.UIDisplayText().Text('Ctrl + left drag: pull a body    Esc: release'),
            ui.UIDisplayText().Text('C: cameras    W: contacts and collision meshes'),
        )
        return [hud, panel]

    def _update_hud(self) -> None:
        hud = self._data.hud
        hud.viewer_fps = self.fps
        hud.overlays = [name for name, on in (('cameras', self.interaction.show_cameras),
                                              ('contacts', self.interaction.show_contacts),
                                              ('collisions', self.interaction.show_collisions))
                        if on]
        hud.cameras_without_tf = sorted(
            name for name, camera in self._data.cameras.items()
            if camera.pose is None) if self.interaction.show_cameras else []
        drag = self.interaction.drag
        hud.drag = f'{drag.body}/{drag.link}' if drag else None
        lines = hud_lines(hud)
        self._hud_text = (lines + [''] * _HUD_LINES)[:_HUD_LINES]
