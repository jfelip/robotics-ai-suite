# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Orbit camera: a camera on a sphere around a focus point, z up."""

from typing import Sequence

import numpy as np

_MAX_PITCH = np.radians(89.0)


class OrbitCamera:
    """Camera that orbits, pans and zooms around a focus point.

    Pitch is positive when the camera looks down. The camera never rolls.

    Args:
        rotate_speed: Radians per pixel of mouse motion when orbiting.
        zoom_factor: Distance factor per scroll step.
        min_radius: Closest distance to the focus point [m].
        max_radius: Farthest distance to the focus point [m].
    """

    def __init__(self, rotate_speed: float = 0.005, zoom_factor: float = 1.15,
                 min_radius: float = 0.05, max_radius: float = 100.0) -> None:
        self.rotate_speed = rotate_speed
        self.zoom_factor = zoom_factor
        self.min_radius = min_radius
        self.max_radius = max_radius
        self.center = np.zeros(3)
        self.yaw = 0.0
        self.pitch = 0.3
        self.radius = 2.0

    @property
    def forward(self) -> np.ndarray:
        """Return the unit view direction in the world frame."""
        cp = np.cos(self.pitch)
        return np.array([cp * np.cos(self.yaw), cp * np.sin(self.yaw), -np.sin(self.pitch)])

    @property
    def left(self) -> np.ndarray:
        """Return the unit left direction of the image in the world frame."""
        return np.array([-np.sin(self.yaw), np.cos(self.yaw), 0.0])

    @property
    def up(self) -> np.ndarray:
        """Return the unit up direction of the image in the world frame."""
        return np.cross(self.forward, self.left)

    @property
    def eye(self) -> np.ndarray:
        """Return the camera position in the world frame."""
        return self.center - self.radius * self.forward

    def look_at(self, eye: Sequence[float], target: Sequence[float]) -> None:
        """Place the camera at ``eye`` looking at ``target``, which becomes the focus."""
        eye = np.asarray(eye, dtype=float)
        target = np.asarray(target, dtype=float)
        offset = target - eye
        distance = float(np.linalg.norm(offset))
        if distance < 1e-9:
            return
        direction = offset / distance
        self.center = target
        self.radius = float(np.clip(distance, self.min_radius, self.max_radius))
        self.yaw = float(np.arctan2(direction[1], direction[0]))
        self.pitch = float(np.clip(np.arcsin(-direction[2]), -_MAX_PITCH, _MAX_PITCH))

    def focus(self, point: Sequence[float]) -> None:
        """Turn toward ``point`` from where the camera is, and orbit around it from now on."""
        self.look_at(self.eye, point)

    def orbit(self, dx: float, dy: float) -> None:
        """Orbit by a mouse motion in pixels: dragging right swings the camera to the left."""
        self.yaw -= self.rotate_speed * dx
        self.pitch = float(np.clip(self.pitch + self.rotate_speed * dy, -_MAX_PITCH, _MAX_PITCH))

    def pan(self, dx: float, dy: float, viewport_height: float, fovy: float) -> None:
        """Move the focus so the scene follows the cursor, for a mouse motion in pixels."""
        if viewport_height <= 0:
            return
        metres_per_pixel = 2.0 * self.radius * np.tan(fovy / 2.0) / viewport_height
        self.center = self.center + metres_per_pixel * (dx * self.left + dy * self.up)

    def zoom(self, steps: float) -> None:
        """Move toward the focus for positive scroll steps, away for negative ones."""
        self.radius = float(np.clip(self.radius / (self.zoom_factor ** steps),
                                    self.min_radius, self.max_radius))

    def pose_matrix(self) -> np.ndarray:
        """Camera-to-world transform with x forward, y left and z up (SAPIEN convention)."""
        pose = np.eye(4)
        pose[:3, 0] = self.forward
        pose[:3, 1] = self.left
        pose[:3, 2] = self.up
        pose[:3, 3] = self.eye
        return pose

    def gl_model_matrix(self) -> np.ndarray:
        """Camera-to-world transform with x right, y up and z back (OpenGL convention)."""
        pose = np.eye(4)
        pose[:3, 0] = -self.left
        pose[:3, 1] = self.up
        pose[:3, 2] = -self.forward
        pose[:3, 3] = self.eye
        return pose
