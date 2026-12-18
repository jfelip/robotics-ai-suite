# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Optional passive MuJoCo debug viewer bridge."""

import os
from typing import Optional


class MujocoViewerBridge:
    """
    Manage an optional passive MuJoCo debug window.

    When ``use_gui`` is requested on the MuJoCo physics backend (``debug_gui``),
    this helper opens ``mujoco.viewer.launch_passive`` if the viewer dependency
    is installed and a display is present. With ``mujoco-core`` (headless
    physics), it degrades cleanly because the interactive simulator viewer is
    provided by ``physics_sim_view`` (``show_gui:=true``).
    """

    def __init__(self, enabled: bool) -> None:
        """Create the bridge."""
        self._enabled = bool(enabled)
        self._handle: Optional[object] = None
        self._warned = False

    def attach(self, model: object, data: object) -> None:
        """Open or reopen the passive viewer for a compiled model and data."""
        self.close()
        if not self._enabled:
            return
        if not os.environ.get('DISPLAY') and not os.environ.get('WAYLAND_DISPLAY'):
            self._warn_once(
                'MuJoCo debug_gui requested without DISPLAY; running headless '
                '(use show_gui:=true for the SAPIEN interactive viewer).'
            )
            return
        try:
            import mujoco.viewer  # type: ignore[import-not-found]
            self._handle = mujoco.viewer.launch_passive(model, data)
        except Exception as exc:
            self._warn_once(
                f'MuJoCo passive viewer unavailable ({exc}); running headless '
                '(use show_gui:=true for the SAPIEN interactive viewer).'
            )
            self._handle = None

    def sync(self) -> None:
        """Synchronize the passive viewer if open."""
        if self._handle is None:
            return
        try:
            if self._handle.is_running():
                self._handle.sync()
            else:
                self.close()
        except Exception:
            self.close()

    def set_camera(self, pos: object, dist: float, pitch: float, yaw: float) -> None:
        """Update the passive viewer camera if open."""
        if self._handle is None:
            return
        try:
            cam = self._handle.cam
            cam.lookat[:] = pos
            cam.distance = float(dist)
            cam.elevation = float(pitch)
            cam.azimuth = float(yaw)
        except Exception:
            pass

    def close(self) -> None:
        """Close the passive viewer if open."""
        if self._handle is not None:
            try:
                self._handle.close()
            except Exception:
                pass
            self._handle = None

    def _warn_once(self, message: str) -> None:
        if not self._warned:
            self._warned = True
            print(f'[physics_sim_mujoco] {message}')
