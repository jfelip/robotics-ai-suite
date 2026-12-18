# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Tests of the SAPIEN render backend.

The axis and factory tests need no GPU. The rendering test needs the sapien
package and a Vulkan device, and is skipped without them.
"""

import numpy as np
from psv_core.render_backends import get_available_backends
from psv_core.render_backends.generic_render_engine import CameraIntrinsics, LinkState
from psv_core.render_backends.render_engine_sapien import _GL_TO_SAPIEN, RenderEngineSapien
import pytest


def test_gl_camera_axes_map_to_sapien_axes():
    """SAPIEN x forward, y left, z up equal OpenGL -z, -x and +y."""
    rotation = (np.eye(4) @ _GL_TO_SAPIEN)[:3, :3]
    np.testing.assert_array_equal(rotation[:, 0], [0.0, 0.0, -1.0])
    np.testing.assert_array_equal(rotation[:, 1], [-1.0, 0.0, 0.0])
    np.testing.assert_array_equal(rotation[:, 2], [0.0, 1.0, 0.0])


def test_factory_lists_sapien():
    assert 'sapien' in get_available_backends()


@pytest.fixture
def engine():
    pytest.importorskip('sapien')
    render = RenderEngineSapien()
    if not render.start():
        pytest.skip('no Vulkan device for SAPIEN')
    yield render
    render.stop()


def test_box_color_and_metric_depth(engine):
    """A box 1 m in front of the camera reads 1 m minus half its depth."""
    width, height = 160, 120
    intrinsics = CameraIntrinsics(width, height, 100.0, 100.0, width / 2.0, height / 2.0,
                                  0.01, 10.0)
    # OpenGL camera at the origin looking along -z.
    assert engine.add_camera('cam', 'cam_frame', intrinsics, np.eye(4))
    engine.add_body('scene', '')
    engine.update_link_poses('scene', [LinkState(
        name='box', position=(0.0, 0.0, -1.0), orientation=(0.0, 0.0, 0.0, 1.0),
        scale=(0.4, 0.4, 0.2), mesh_resource='primitive:box',
        material_color=(0.8, 0.1, 0.1, 1.0))])

    color, depth = engine.render_camera('cam')

    assert color.shape == (height, width, 3) and color.dtype == np.uint8
    assert depth.shape == (height, width) and depth.dtype == np.float32
    assert depth[height // 2, width // 2] == pytest.approx(0.9, abs=0.005)
    assert depth[0, 0] == 0.0
    np.testing.assert_array_equal(color[0, 0], engine._background)
    red, green, blue = color[height // 2, width // 2].astype(int)
    assert red > green and red > blue


def test_unchanged_camera_pose_keeps_scene_clean(engine):
    """A static camera pose does not mark the scene dirty; a moved one does."""
    intrinsics = CameraIntrinsics(64, 48, 40.0, 40.0, 32.0, 24.0, 0.01, 10.0)
    engine.add_camera('a', 'a', intrinsics, np.eye(4))
    engine.render_cameras(['a'])
    assert not engine._scene_dirty
    engine.update_camera_pose('a', np.eye(4))
    assert not engine._scene_dirty
    moved = np.eye(4)
    moved[0, 3] = 0.1
    engine.update_camera_pose('a', moved)
    assert engine._scene_dirty


def test_batched_render_matches_single_camera_render(engine):
    """Rendering cameras as one batch returns the same images as one by one."""
    eye = np.eye(4)
    eye[:3, 3] = [0.0, -0.6, 0.2]
    eye[:3, :3] = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]])
    engine.add_body('scene', '')
    engine.update_link_poses('scene', [LinkState(
        name='box', position=(0.0, 0.0, 0.0), orientation=(0.0, 0.0, 0.0, 1.0),
        scale=(0.2, 0.2, 0.2), mesh_resource='primitive:box',
        material_color=(0.2, 0.6, 0.2, 1.0))])
    for name, width in [('left', 96), ('right', 64)]:
        intrinsics = CameraIntrinsics(width, 72, 60.0, 60.0, width / 2.0, 36.0, 0.01, 10.0)
        engine.add_camera(name, name, intrinsics, eye)
    batch = engine.render_cameras(['left', 'right'])
    for name in ['left', 'right']:
        color, depth = engine.render_camera(name)
        np.testing.assert_array_equal(batch[name][0], color)
        np.testing.assert_array_equal(batch[name][1], depth)


def test_unchanged_scene_returns_the_stored_images(engine, monkeypatch):
    """Only cameras whose images are out of date are rendered and read back."""
    intrinsics = CameraIntrinsics(64, 48, 40.0, 40.0, 32.0, 24.0, 0.01, 10.0)
    engine.add_camera('a', 'a', intrinsics, np.eye(4))
    engine.add_camera('b', 'b', intrinsics, np.eye(4))
    reads = []
    read_camera = engine._read_camera
    monkeypatch.setattr(engine, '_read_camera', lambda name: reads.append(name)
                        or read_camera(name))
    first = engine.render_cameras(['a'])
    assert reads == ['a']
    again = engine.render_cameras(['a', 'b'])
    assert reads == ['a', 'b']  # 'a' still shows the scene; 'b' had no picture
    assert again['a'][0] is first['a'][0]
    moved = np.eye(4)
    moved[0, 3] = 0.1
    engine.update_camera_pose('b', moved)
    engine.render_cameras(['a', 'b'])
    assert sorted(reads[2:]) == ['a', 'b']
