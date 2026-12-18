# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Viewer camera, cursor geometry, input handling, overlays and HUD; no GPU needed."""

from types import SimpleNamespace

import numpy as np
from psv_core.viewer.geometry import cursor_ray, intersect_plane, link_to_world, world_to_link
from psv_core.viewer.hud import format_sim_time, hud_lines, HudData
from psv_core.viewer.interaction import InputSnapshot, Interaction, Mode, PickResult
from psv_core.viewer.labels import camera_label_lines, label_size, render_label
from psv_core.viewer.orbit_camera import OrbitCamera
from psv_core.viewer.overlays import (camera_color, CAMERA_COLORS, contact_arrows,
                                      ContactStyle, frustum_edge_axes, frustum_segments,
                                      rotation_x_to, unit_arrow_mesh, unit_segment_mesh)
import pytest
import trimesh

FOVY = np.radians(60.0)
SIZE = (800, 600)
IDENTITY = (0.0, 0.0, 0.0, 1.0)


def camera_at(eye, target):
    camera = OrbitCamera()
    camera.look_at(eye, target)
    return camera


# ── Orbit camera ──────────────────────────────────────────────────────

def test_look_at_points_the_camera_at_the_target():
    camera = camera_at((2.0, 0.0, 1.0), (0.0, 0.0, 0.0))
    np.testing.assert_allclose(camera.eye, [2.0, 0.0, 1.0], atol=1e-12)
    np.testing.assert_allclose(camera.forward, -np.array([2.0, 0.0, 1.0]) / np.sqrt(5.0),
                               atol=1e-12)
    assert camera.radius == pytest.approx(np.sqrt(5.0))


def test_camera_frames_are_orthonormal_and_consistent():
    camera = camera_at((1.0, 2.0, 1.5), (0.2, -0.1, 0.3))
    for pose in (camera.pose_matrix(), camera.gl_model_matrix()):
        np.testing.assert_allclose(pose[:3, :3] @ pose[:3, :3].T, np.eye(3), atol=1e-12)
        assert np.linalg.det(pose[:3, :3]) == pytest.approx(1.0)
    np.testing.assert_allclose(camera.gl_model_matrix()[:3, 2], -camera.pose_matrix()[:3, 0])
    assert camera.up[2] > 0.0


def test_focus_keeps_the_eye_and_centres_the_point():
    camera = camera_at((2.0, 0.0, 1.0), (0.0, 0.0, 0.0))
    eye = camera.eye.copy()
    camera.focus((0.0, 0.5, 0.2))
    np.testing.assert_allclose(camera.eye, eye, atol=1e-12)
    np.testing.assert_allclose(camera.center, [0.0, 0.5, 0.2])


def test_orbit_keeps_the_distance_and_clamps_pitch():
    camera = camera_at((2.0, 0.0, 1.0), (0.0, 0.0, 0.0))
    radius = camera.radius
    camera.orbit(100.0, 0.0)
    assert camera.radius == pytest.approx(radius)
    np.testing.assert_allclose(np.linalg.norm(camera.eye - camera.center), radius)
    camera.orbit(0.0, 1e6)
    assert camera.pitch == pytest.approx(np.radians(89.0))


def test_pan_moves_the_focus_by_the_scene_under_the_cursor():
    camera = camera_at((0.0, -2.0, 0.0), (0.0, 0.0, 0.0))
    camera.pan(SIZE[1] / 2.0, 0.0, SIZE[1], FOVY)
    expected = camera.radius * np.tan(FOVY / 2.0)
    np.testing.assert_allclose(camera.center, expected * camera.left, atol=1e-12)


def test_zoom_moves_toward_the_focus_within_limits():
    camera = camera_at((2.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    camera.zoom(1.0)
    assert camera.radius == pytest.approx(2.0 / camera.zoom_factor)
    camera.zoom(1000.0)
    assert camera.radius == pytest.approx(camera.min_radius)


# ── Cursor geometry ───────────────────────────────────────────────────

def test_cursor_ray_through_the_centre_is_the_view_direction():
    camera = camera_at((1.0, 1.0, 1.0), (0.0, 0.0, 0.0))
    origin, direction = cursor_ray(camera.gl_model_matrix(), FOVY, SIZE[0] / 2, SIZE[1] / 2,
                                   *SIZE)
    np.testing.assert_allclose(origin, camera.eye)
    np.testing.assert_allclose(direction, camera.forward, atol=1e-12)


def test_cursor_ray_at_the_top_edge_is_half_the_field_of_view_up():
    camera = camera_at((-2.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    _, direction = cursor_ray(camera.gl_model_matrix(), FOVY, SIZE[0] / 2, 0.0, *SIZE)
    assert np.degrees(np.arctan2(direction[2], direction[0])) == pytest.approx(30.0)
    _, direction = cursor_ray(camera.gl_model_matrix(), FOVY, SIZE[0], SIZE[1] / 2, *SIZE)
    assert direction[1] < 0.0  # the right edge of the image is -y when looking along +x


def test_plane_intersection():
    hit = intersect_plane(np.zeros(3), np.array([1.0, 0, 0]), np.array([2.0, 5, 5]),
                          np.array([1.0, 0, 0]))
    np.testing.assert_allclose(hit, [2.0, 0, 0])
    assert intersect_plane(np.zeros(3), np.array([0.0, 1, 0]), np.array([2.0, 0, 0]),
                           np.array([1.0, 0, 0])) is None
    assert intersect_plane(np.zeros(3), np.array([-1.0, 0, 0]), np.array([2.0, 0, 0]),
                           np.array([1.0, 0, 0])) is None


def test_link_frame_round_trip():
    pos, quat = (0.3, -0.2, 1.0), (0.0, 0.0, np.sqrt(0.5), np.sqrt(0.5))
    local = world_to_link((0.3, 0.0, 1.0), pos, quat)
    np.testing.assert_allclose(local, [0.2, 0.0, 0.0], atol=1e-12)
    np.testing.assert_allclose(link_to_world(local, pos, quat), [0.3, 0.0, 1.0], atol=1e-12)


# ── Interaction ───────────────────────────────────────────────────────

class FakePicker:
    def __init__(self, result=None):
        self.result = result

    def pick(self, x, y):
        return self.result


def interaction(result=None, draggable=True):
    camera = camera_at((-2.0, 0.0, 0.5), (0.0, 0.0, 0.5))
    poses = {('box', 'base'): ((0.0, 0.0, 0.5), IDENTITY)}
    return Interaction(camera, FakePicker(result), lambda body, link: poses.get((body, link)),
                       lambda body: draggable, FOVY)


def frame(**kwargs):
    values = {'mouse': (SIZE[0] / 2, SIZE[1] / 2), 'size': SIZE}
    values.update(kwargs)
    return InputSnapshot(**values)


def test_left_drag_orbits_and_release_returns_to_idle():
    ui = interaction()
    yaw = ui.camera.yaw
    ui.update(frame(left=True))
    assert ui.mode == Mode.ORBIT
    ui.update(frame(left=True, delta=(50.0, 0.0)))
    assert ui.camera.yaw != yaw
    ui.update(frame())
    assert ui.mode == Mode.IDLE


@pytest.mark.parametrize('button', ['right', 'middle'])
def test_right_and_middle_drags_pan(button):
    ui = interaction()
    center = ui.camera.center.copy()
    ui.update(frame(**{button: True}))
    ui.update(frame(**{button: True}, delta=(10.0, 0.0)))
    assert ui.mode == Mode.PAN
    assert not np.allclose(ui.camera.center, center)


def test_scroll_zooms():
    ui = interaction()
    radius = ui.camera.radius
    ui.update(frame(wheel=1.0))
    assert ui.camera.radius < radius


def test_ctrl_left_drag_grabs_the_point_under_the_cursor():
    ui = interaction(PickResult('box', 'base', np.array([-0.1, 0.0, 0.5])))
    ui.update(frame(left=True, ctrl=True))
    assert ui.mode == Mode.DRAG
    np.testing.assert_allclose(ui.drag.anchor_local, [-0.1, 0.0, 0.0])
    np.testing.assert_allclose(ui.drag.target, [-0.1, 0.0, 0.5])
    # Moving the cursor up moves the target up on the plane facing the camera.
    ui.update(frame(left=True, mouse=(SIZE[0] / 2, SIZE[1] / 2 - 100.0)))
    assert ui.drag.target[2] > 0.5
    assert ui.drag.target[0] == pytest.approx(-0.1)
    np.testing.assert_allclose(ui.anchor_world(), [-0.1, 0.0, 0.5])
    ui.update(frame())
    assert ui.drag is None and ui.mode == Mode.IDLE


def test_ctrl_left_on_a_static_body_or_background_orbits():
    ui = interaction(PickResult('floor', 'base', np.zeros(3)), draggable=False)
    ui.update(frame(left=True, ctrl=True))
    assert ui.mode == Mode.ORBIT and ui.drag is None
    ui = interaction(None)
    ui.update(frame(left=True, ctrl=True))
    assert ui.mode == Mode.ORBIT


def test_escape_releases_a_drag():
    ui = interaction(PickResult('box', 'base', np.array([-0.1, 0.0, 0.5])))
    ui.update(frame(left=True, ctrl=True))
    ui.update(frame(left=True, pressed_keys={'esc'}))
    assert ui.drag is None and ui.mode == Mode.IDLE


def test_f_focuses_on_the_picked_point_and_c_toggles_the_cameras():
    ui = interaction(PickResult('box', 'base', np.array([0.0, 0.3, 0.2])))
    ui.update(frame(pressed_keys={'f', 'c'}))
    np.testing.assert_allclose(ui.camera.center, [0.0, 0.3, 0.2])
    assert ui.selected_body == 'box'
    assert ui.show_cameras and not (ui.show_contacts or ui.show_collisions)
    ui.update(frame(pressed_keys={'c'}))
    assert not ui.show_cameras


def test_w_toggles_contacts_and_collision_meshes_together():
    ui = interaction()
    ui.update(frame(pressed_keys={'w'}))
    assert ui.show_contacts and ui.show_collisions
    ui.update(frame(pressed_keys={'w'}))
    assert not ui.show_contacts and not ui.show_collisions
    ui.show_contacts = True  # one on from the panel: W turns both on
    ui.update(frame(pressed_keys={'w'}))
    assert ui.show_contacts and ui.show_collisions


# ── Overlays ──────────────────────────────────────────────────────────

def contact(force, body_a='apple', body_b='floor'):
    vec = lambda x, y, z: SimpleNamespace(x=x, y=y, z=z)  # noqa: E731
    return SimpleNamespace(position=vec(1.0, 2.0, 0.0), normal=vec(0.0, 0.0, 2.0),
                           wrench=SimpleNamespace(force=vec(0.0, 0.0, force)),
                           body_a=body_a, body_b=body_b)


def test_contact_arrows_scale_clamp_sort_and_filter():
    style = ContactStyle(metres_per_newton=0.01, min_length=0.01, max_length=0.15,
                         max_contacts=2)
    arrows = contact_arrows([contact(0.0), contact(5.0), contact(100.0)], style)
    assert [a.length for a in arrows] == pytest.approx([0.15, 0.05])
    np.testing.assert_allclose(arrows[0].direction, [0, 0, 1])
    assert arrows[0].color[0] == pytest.approx(1.0)
    only_cup = contact_arrows([contact(5.0), contact(5.0, 'cup', 'floor')], style, body='cup')
    assert len(only_cup) == 1


def test_rotation_x_to_maps_the_x_axis():
    for direction in ([0, 0, 1.0], [1.0, 0, 0], [0.3, -0.4, 0.5]):
        unit = np.asarray(direction) / np.linalg.norm(direction)
        rot = rotation_x_to(unit)
        np.testing.assert_allclose(rot @ [1, 0, 0], unit, atol=1e-12)
        np.testing.assert_allclose(rot.T @ rot, np.eye(3), atol=1e-12)


def test_frustum_edges_follow_the_pose_and_intrinsics():
    gl_pose = np.eye(4)
    gl_pose[:3, 3] = [1.0, 2.0, 3.0]
    segments = frustum_segments(gl_pose, 640, 480, 320.0, 320.0, 320.0, 240.0, 0.5)
    assert len(segments) == 8
    for start, _ in segments[:4]:
        np.testing.assert_allclose(start, [1.0, 2.0, 3.0])
    top_left = segments[0][1]
    # 90 degree horizontal field of view; the image top is +y, the view is -z (OpenGL).
    np.testing.assert_allclose(top_left, [1.0 - 0.5, 2.0 + 0.375, 3.0 - 0.5])
    np.testing.assert_allclose(segments[4][0], segments[0][1])
    np.testing.assert_allclose(segments[7][1], segments[0][1])


def test_unit_segment_mesh_spans_zero_to_one_along_x():
    vertices, triangles = unit_segment_mesh()
    mesh = trimesh.Trimesh(vertices, triangles, process=True)
    assert mesh.is_watertight and mesh.volume == pytest.approx(1.0)
    assert (vertices[:, 0].min(), vertices[:, 0].max()) == (0.0, 1.0)


def test_camera_colours_cycle():
    assert camera_color(0) == CAMERA_COLORS[0]
    assert camera_color(len(CAMERA_COLORS)) == CAMERA_COLORS[0]
    assert camera_color(1) != camera_color(0)


def test_camera_label_shows_rate_format_topic_and_frame():
    assert camera_label_lines('front_yn', 'front_yn_color_optical_frame', 44.4, '848x480',
                              'rgb8', '/front_yn/color/image_raw') == [
        'front_yn  44 Hz', '848x480  rgb8', '/front_yn/color/image_raw',
        'frame front_yn_color_optical_frame']
    assert camera_label_lines('d405', 'd405_frame', None, '424x240', 'rgb8', '')[0] == \
        'd405  -- Hz'
    assert '' not in camera_label_lines('d405', 'd405_frame', None, '424x240', '', '')
    lines = camera_label_lines('front_yn', 'front_yn_color_optical_frame', 999.9, '848x480',
                               'rgb8', '/front_yn/color/image_raw')
    width, height = label_size(lines)
    image = render_label(lines, (width, height), (1.0, 0.5, 0.0, 1.0))
    assert image.shape == (height, width, 4) and image.dtype == np.uint8
    assert (image[..., 3] == 255).all()
    assert (image[..., :3] > 200).any()  # text drawn


def test_only_the_two_image_edges_at_pixel_zero_are_tagged():
    gl_pose = np.eye(4)
    segments = frustum_segments(gl_pose, 640, 480, 320.0, 320.0, 320.0, 240.0, 0.5)
    axes = frustum_edge_axes()
    assert axes == (None, None, None, None, 'x', None, None, 'y')
    origin = segments[0][1]  # pixel (0, 0), the top-left image corner
    for index, axis in ((4, 'x'), (7, 'y')):
        start, end = segments[index]
        touching = start if index == 4 else end
        np.testing.assert_allclose(touching, origin)
        direction = (end - start) / np.linalg.norm(end - start)
        expected = np.array([1.0, 0.0, 0.0]) if axis == 'x' else np.array([0.0, 1.0, 0.0])
        np.testing.assert_allclose(np.abs(direction), np.abs(expected), atol=1e-9)


def test_unit_arrow_mesh_is_closed_and_outward():
    vertices, triangles = unit_arrow_mesh()
    mesh = trimesh.Trimesh(vertices, triangles, process=True)
    assert mesh.is_watertight
    assert mesh.volume > 0.0
    assert vertices[:, 0].min() == pytest.approx(0.0)
    assert vertices[:, 0].max() == pytest.approx(1.0)


# ── HUD ───────────────────────────────────────────────────────────────

def test_sim_time_format():
    assert format_sim_time(None) == '--'
    assert format_sim_time(3723.4567) == '1:02:03.457'


def test_hud_lines_show_clock_rtf_and_timestep():
    lines = hud_lines(HudData(sim_time=12.5, engine='pybullet', timestep=1.0 / 240.0,
                              n_substeps=1, real_time_factor=0.98, step_rate=235.0,
                              viewer_fps=30.0, camera_rate=41.0))
    text = '\n'.join(lines)
    assert '0:00:12.500' in text and 'running' in text
    assert '0.98x' in text
    assert 'dt 4.167 ms' in text and '235 Hz' in text
    assert 'viewer 30 fps' in text and 'cameras 41 Hz' in text
    assert 'paused' in hud_lines(HudData(paused=True))[0]
    assert 'No TF for  d405' in hud_lines(HudData(cameras_without_tf=['d405']))
