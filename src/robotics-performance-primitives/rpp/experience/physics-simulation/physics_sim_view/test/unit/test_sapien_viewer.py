# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""SAPIEN viewer support: overlays stay out of camera images, picking and camera conventions.

The overlay test needs the sapien package and a Vulkan device. The window tests also
need a display, and are skipped without one.
"""

import os
from types import SimpleNamespace

import numpy as np
from psv_core.render_backends.generic_render_engine import CameraIntrinsics, LinkState
from psv_core.render_backends.render_engine_sapien import RenderEngineSapien
from psv_core.viewer.interaction import DragState
from psv_core.viewer.scene_data import CameraOverlay, ViewerSceneData
import pytest

WIDTH, HEIGHT = 160, 120
IDENTITY = (0.0, 0.0, 0.0, 1.0)


@pytest.fixture
def engine():
    pytest.importorskip('sapien')
    render = RenderEngineSapien()
    if not render.start():
        pytest.skip('no Vulkan device for SAPIEN')
    yield render
    render.stop()


def add_box(engine, body='scene', link='box', z=-1.0):
    engine.add_body(body, '')
    engine.update_link_poses(body, [LinkState(
        name=link, position=(0.0, 0.0, z), orientation=IDENTITY, scale=(0.4, 0.4, 0.2),
        mesh_resource='primitive:box', material_color=(0.2, 0.2, 0.8, 1.0))])


def red_pixels(color):
    rgb = color.astype(int)
    return int(((rgb[..., 0] > 180) & (rgb[..., 1] < 80) & (rgb[..., 2] < 80)).sum())


def test_registered_overlays_never_reach_camera_images(engine):
    import sapien
    intrinsics = CameraIntrinsics(WIDTH, HEIGHT, 100.0, 100.0, WIDTH / 2.0, HEIGHT / 2.0,
                                  0.01, 10.0)
    engine.add_camera('cam', 'cam_frame', intrinsics, np.eye(4))
    add_box(engine)

    body = sapien.render.RenderBodyComponent()
    body.attach(sapien.render.RenderShapeBox(
        [0.05, 0.05, 0.05], sapien.render.RenderMaterial(base_color=[1.0, 0.0, 0.0, 1.0])))
    entity = sapien.Entity()
    entity.add_component(body)
    entity.set_pose(sapien.Pose([0.0, 0.0, -0.6]))
    engine.scene.add_entity(entity)

    engine._scene_dirty = True
    color, _ = engine.render_camera('cam')
    assert red_pixels(color) > 50  # an unregistered body is part of the scene

    engine.register_overlay(body)
    engine._scene_dirty = True
    color, _ = engine.render_camera('cam')
    assert red_pixels(color) == 0
    assert body.visibility == 1.0  # restored for the viewer after the camera pass


def test_link_lookup_by_entity_id(engine):
    add_box(engine, 'table', 'top')
    entity = engine._link_entities['table']['top']
    assert engine.link_at(entity.per_scene_id) == ('table', 'top')
    assert engine.link_at(10_000) is None


needs_display = pytest.mark.skipif(not os.environ.get('DISPLAY'), reason='no display')


@needs_display
def test_window_camera_convention_and_picking(engine):
    viewer = engine.create_viewer(width=320, height=240, eye=(-2.0, 0.0, 0.5),
                                  target=(0.0, 0.0, 0.5))
    add_box(engine, 'box', 'base', z=0.5)
    data = ViewerSceneData(link_poses={('box', 'base'): ((0.0, 0.0, 0.5), IDENTITY)})
    for _ in range(3):
        viewer.frame(data)
    np.testing.assert_allclose(viewer.window.get_camera_model_matrix(),
                               viewer.camera.gl_model_matrix(), atol=1e-5)
    hit = viewer.pick(160, 120)
    assert hit is not None and (hit.body, hit.link) == ('box', 'base')
    # The box is 0.4 m deep along x, so its near face is at x = -0.2.
    np.testing.assert_allclose(hit.point, [-0.2, 0.0, 0.5], atol=0.01)
    viewer.close()


BOX_URDF = """<robot name="box"><link name="base">
  <collision><origin xyz="0 0 0.1"/><geometry><box size="0.2 0.2 0.2"/></geometry></collision>
</link></robot>
"""


@needs_display
def test_overlays_draw_and_resize(engine, tmp_path):
    urdf = tmp_path / 'box.urdf'
    urdf.write_text(BOX_URDF, encoding='utf-8')
    viewer = engine.create_viewer(width=320, height=240, show_contacts=True,
                                  show_collisions=True)
    add_box(engine, 'box', 'base', z=0.5)
    vec = lambda x, y, z: SimpleNamespace(x=x, y=y, z=z)  # noqa: E731
    contact = SimpleNamespace(position=vec(0, 0, 0.4), normal=vec(0, 0, 1),
                              wrench=SimpleNamespace(force=vec(0, 0, 5.0)),
                              body_a='box', body_b='floor')
    data = ViewerSceneData(link_poses={('box', 'base'): ((0.0, 0.0, 0.5), IDENTITY)},
                           contacts=[contact], urdf_paths={'box': str(urdf)})
    viewer.interaction.drag = DragState('box', 'base', np.zeros(3), np.array([0.0, 0.3, 0.5]),
                                        np.array([1.0, 0.0, 0.0]))
    for _ in range(2):
        viewer.frame(data)
    arrow = viewer._contact_arrows[0]
    assert arrow.body.visibility == 1.0
    np.testing.assert_allclose(arrow.body._internal_node.scale[0], 0.05, atol=1e-6)
    np.testing.assert_allclose(viewer._drag_arrow.body._internal_node.scale[0], 0.3, atol=1e-6)
    overlay = viewer._collision_overlays[('box', 'base')]
    assert overlay.body.visibility > 0.0
    # The collision overlay is pickable and reports its link; the arrows are not pickable.
    assert viewer._overlay_links[overlay.entity.per_scene_id] == ('box', 'base')
    viewer.interaction.show_contacts = False
    viewer.frame(data)
    assert arrow.body.visibility == 0.0
    viewer.close()


@needs_display
def test_camera_overlay_draws_frustums_and_labels(engine):
    viewer = engine.create_viewer(width=320, height=240, show_cameras=True,
                                  eye=(-2.0, 0.0, 1.0), target=(0.0, 0.0, 0.5))
    pose = np.eye(4)
    pose[:3, 3] = [0.0, 0.0, 1.0]
    camera = CameraOverlay(name='front', frame_id='front_optical', pose=pose, width=640,
                           height=480, fx=320.0, fy=320.0, cx=320.0, cy=240.0, rate=30.0)
    data = ViewerSceneData(cameras={'front': camera})
    for _ in range(2):
        viewer.frame(data)
    marker = viewer._camera_markers['front']
    assert all(edge.body.visibility == 1.0 for edge in marker.edges)
    assert marker.label.body.visibility == 1.0
    assert marker.label.lines == ['front  30 Hz', '640x480', 'frame front_optical']
    # The overlays are registered, so the cameras never see them.
    assert marker.label.body in engine._overlays
    viewer.interaction.show_cameras = False
    viewer.frame(data)
    assert marker.label.body.visibility == 0.0
    assert all(edge.body.visibility == 0.0 for edge in marker.edges)
    viewer.close()


@needs_display
def test_selected_camera_shows_its_last_image_without_rendering(engine):
    intrinsics = CameraIntrinsics(WIDTH, HEIGHT, 100.0, 100.0, WIDTH / 2.0, HEIGHT / 2.0,
                                  0.01, 10.0)
    engine.add_camera('cam', 'cam_frame', intrinsics, np.eye(4))
    add_box(engine)
    engine.render_cameras(['cam'])
    viewer = engine.create_viewer(width=320, height=240, eye=(-2.0, 0.0, 1.0),
                                  target=(0.0, 0.0, 0.5))
    camera = CameraOverlay(name='cam', frame_id='cam_frame', pose=np.eye(4), width=WIDTH,
                           height=HEIGHT, fx=100.0, fy=100.0, cx=WIDTH / 2.0, cy=HEIGHT / 2.0,
                           rate=30.0, image=engine.last_color_image('cam'), serial=1)
    data = ViewerSceneData(cameras={'cam': camera})
    viewer._view_name = 'cam'
    viewer.frame(data)
    panel = viewer._view_panels['cam']
    assert panel.image.serial == 1
    assert panel.image.body.visibility == 1.0
    viewer._view_name = None
    viewer.frame(data)
    assert panel.image.body.visibility == 0.0
