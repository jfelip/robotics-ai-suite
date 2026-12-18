# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Mouse and keyboard handling of the viewer, as a state machine over input snapshots.

Bindings (MuJoCo-like):

* left drag: orbit around the focus point
* right or middle drag: pan
* scroll: zoom
* Ctrl + left drag on a body: pull the grabbed point toward the cursor
* F: focus on the point under the cursor
* C: toggle the camera overlay (frustums, publish rates and frames)
* W: toggle the collision overlays (contacts and collision meshes) together
* Esc: release a drag
"""

from dataclasses import dataclass, field
from enum import Enum
from typing import Callable, Optional, Protocol, Sequence, Set, Tuple

import numpy as np

from psv_core.viewer.geometry import cursor_ray, intersect_plane, link_to_world, world_to_link
from psv_core.viewer.orbit_camera import OrbitCamera


@dataclass
class InputSnapshot:
    """Window input of one frame.

    Attributes:
        mouse: Cursor position in pixels, origin top left.
        delta: Cursor motion since the last frame in pixels.
        wheel: Scroll steps since the last frame, positive away from the user.
        left: Left button held.
        right: Right button held.
        middle: Middle button held.
        ctrl: Ctrl held.
        shift: Shift held.
        pressed_keys: Keys pressed this frame, lower case ('f', 'c', 'w', 'esc').
        size: Window size in pixels (width, height).
    """

    mouse: Tuple[float, float] = (0.0, 0.0)
    delta: Tuple[float, float] = (0.0, 0.0)
    wheel: float = 0.0
    left: bool = False
    right: bool = False
    middle: bool = False
    ctrl: bool = False
    shift: bool = False
    pressed_keys: Set[str] = field(default_factory=set)
    size: Tuple[int, int] = (1, 1)


@dataclass
class PickResult:
    """What lies under a pixel: a link of a body and the world point that was hit."""

    body: str
    link: str
    point: np.ndarray


class Picker(Protocol):
    """Finds the link and world point under a window pixel."""

    def pick(self, x: float, y: float) -> Optional[PickResult]:
        """Pick at a pixel; None for the background or a non-scene object."""


@dataclass
class DragState:
    """An active drag as the viewer sees it."""

    body: str
    link: str
    anchor_local: np.ndarray
    target: np.ndarray
    plane_normal: np.ndarray


class Mode(Enum):
    IDLE = 0
    ORBIT = 1
    PAN = 2
    DRAG = 3


LinkPoseLookup = Callable[[str, str], Optional[Tuple[Sequence[float], Sequence[float]]]]


class Interaction:
    """Turns window input into camera motion, drags and overlay toggles.

    Args:
        camera: The orbit camera to move.
        picker: Finds the link and point under the cursor.
        link_pose: Returns the latest (position, xyzw quaternion) of a body link.
        is_draggable: Whether a body may be dragged.
        fovy: Vertical field of view of the window camera [rad].
    """

    def __init__(self, camera: OrbitCamera, picker: Picker, link_pose: LinkPoseLookup,
                 is_draggable: Callable[[str], bool], fovy: float) -> None:
        self.camera = camera
        self.picker = picker
        self.link_pose = link_pose
        self.is_draggable = is_draggable
        self.fovy = fovy
        self.mode = Mode.IDLE
        self.drag: Optional[DragState] = None
        self.show_contacts = False
        self.show_collisions = False
        self.show_cameras = False
        self.selected_body: Optional[str] = None
        self.camera_moved = True
        self._was_left = False
        self._was_pan = False

    def update(self, inp: InputSnapshot) -> None:
        """Process one frame of input."""
        keys = inp.pressed_keys
        if 'esc' in keys:
            self._end_drag()
        if 'c' in keys:
            self.show_cameras = not self.show_cameras
        if 'w' in keys:
            # Both on, unless both are on already.
            both = not (self.show_contacts and self.show_collisions)
            self.show_contacts = self.show_collisions = both
        if 'f' in keys:
            hit = self.picker.pick(*inp.mouse)
            if hit is not None:
                self.camera.focus(hit.point)
                self.selected_body = hit.body
                self.camera_moved = True

        left_pressed = inp.left and not self._was_left
        pan_held = inp.right or inp.middle
        pan_pressed = pan_held and not self._was_pan
        self._was_left = inp.left
        self._was_pan = pan_held

        if self.mode == Mode.IDLE:
            if left_pressed:
                self.mode = Mode.DRAG if inp.ctrl and self._start_drag(inp) else Mode.ORBIT
            elif pan_pressed:
                self.mode = Mode.PAN
        elif self.mode == Mode.ORBIT and not inp.left:
            self.mode = Mode.IDLE
        elif self.mode == Mode.PAN and not pan_held:
            self.mode = Mode.IDLE
        elif self.mode == Mode.DRAG and (not inp.left or self.drag is None):
            self._end_drag()

        dx, dy = inp.delta
        if self.mode == Mode.ORBIT and (dx or dy):
            self.camera.orbit(dx, dy)
            self.camera_moved = True
        elif self.mode == Mode.PAN and (dx or dy):
            self.camera.pan(dx, dy, inp.size[1], self.fovy)
            self.camera_moved = True
        if inp.wheel:
            self.camera.zoom(inp.wheel * (0.25 if inp.shift else 1.0))
            self.camera_moved = True
        if self.mode == Mode.DRAG:
            self._update_target(inp)

    def anchor_world(self) -> Optional[np.ndarray]:
        """World position of the grabbed point at the latest link pose."""
        if self.drag is None:
            return None
        pose = self.link_pose(self.drag.body, self.drag.link)
        if pose is None:
            return None
        return link_to_world(self.drag.anchor_local, *pose)

    def _ray(self, inp: InputSnapshot) -> Tuple[np.ndarray, np.ndarray]:
        return cursor_ray(self.camera.gl_model_matrix(), self.fovy, inp.mouse[0], inp.mouse[1],
                          inp.size[0], inp.size[1])

    def _start_drag(self, inp: InputSnapshot) -> bool:
        hit = self.picker.pick(*inp.mouse)
        if hit is None or not self.is_draggable(hit.body):
            return False
        pose = self.link_pose(hit.body, hit.link)
        if pose is None:
            return False
        point = np.asarray(hit.point, dtype=float)
        self.selected_body = hit.body
        self.drag = DragState(body=hit.body, link=hit.link,
                              anchor_local=world_to_link(point, *pose), target=point,
                              plane_normal=self.camera.forward.copy())
        return True

    def _update_target(self, inp: InputSnapshot) -> None:
        origin, direction = self._ray(inp)
        hit = intersect_plane(origin, direction, self.drag.target, self.drag.plane_normal)
        if hit is not None:
            self.drag.target = hit

    def _end_drag(self) -> None:
        self.drag = None
        if self.mode == Mode.DRAG:
            self.mode = Mode.IDLE
