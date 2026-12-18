# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import numpy as np
from psv_core.viewer.camera_view import next_view, panel_placement, PANEL_WIDTH
import pytest


def test_tab_cycles_through_cameras_then_none():
    names = ['back_yn', 'front_yn', 'd405']
    shown = [None]
    for _ in range(4):
        shown.append(next_view(shown[-1], names))
    assert shown == [None, 'back_yn', 'front_yn', 'd405', None]


def test_no_cameras_keeps_none():
    assert next_view(None, []) is None
    assert next_view('gone', []) is None


def test_removed_camera_restarts_the_cycle():
    assert next_view('gone', ['a', 'b']) == 'a'


def _view(eye=(0.0, 0.0, 1.0)):
    """Viewer pose looking along +x, with left = +y and up = +z."""
    view = np.eye(4)
    view[:3, 3] = eye
    return view


def _ndc(point, view, fovy, aspect):
    """Normalised device coordinates (x right, y up) of a world point."""
    offset = point - view[:3, 3]
    forward, left, up = view[:3, 0], view[:3, 1], view[:3, 2]
    depth = offset @ forward
    half_h = depth * np.tan(fovy / 2.0)
    return np.array([-(offset @ left) / (half_h * aspect), (offset @ up) / half_h])


@pytest.mark.parametrize('window', [(1280, 720), (800, 800)])
def test_panel_sits_in_the_lower_right_corner(window):
    fovy = np.radians(60.0)
    placed = panel_placement(_view(), window, fovy, image_aspect=848 / 480)
    aspect = window[0] / window[1]
    ndc = _ndc(placed.center, _view(), fovy, aspect)
    assert ndc[0] > 0.0 and ndc[1] < 0.0
    # The panel's corners stay inside the window.
    for sx in (-1, 1):
        for sy in (-1, 1):
            corner = placed.center + sx * placed.right * placed.width / 2.0 \
                + sy * placed.up * placed.height / 2.0
            x, y = _ndc(corner, _view(), fovy, aspect)
            assert -1.0 < x < 1.0 and -1.0 < y < 1.0


def test_panel_keeps_the_image_aspect_and_width_fraction():
    fovy = np.radians(60.0)
    placed = panel_placement(_view(), (1280, 720), fovy, image_aspect=424 / 240)
    assert placed.width / placed.height == pytest.approx(424 / 240)
    half_width = 0.5 * np.tan(fovy / 2.0) * (1280 / 720)  # PANEL_DISTANCE is 0.5 m
    assert placed.width == pytest.approx(2.0 * half_width * PANEL_WIDTH)
