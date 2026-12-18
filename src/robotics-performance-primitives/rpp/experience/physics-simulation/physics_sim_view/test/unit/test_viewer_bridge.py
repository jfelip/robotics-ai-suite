# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""ROS glue of the viewer: simulation data in, drag commands out."""

from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np
from psv_core.viewer.interaction import DragState
from psv_core.viewer.scene_data import CameraOverlay
import pytest

# The bridge needs the drag and status messages of physics_sim_interfaces.
viewer_bridge = pytest.importorskip('psv_core.viewer.viewer_bridge')
ViewerBridge = viewer_bridge.ViewerBridge
physics_namespace = viewer_bridge.physics_namespace

# The unit-test conftest mocks geometry_msgs, so messages are plain namespaces here.


def xyz(x=0.0, y=0.0, z=0.0):
    return SimpleNamespace(x=x, y=y, z=z)


def drag_command():
    return SimpleNamespace(header=SimpleNamespace(stamp=None, frame_id=''), body='', link='',
                           anchor=xyz(), target=xyz(), stiffness_scale=1.0, active=False)


@pytest.fixture(autouse=True)
def plain_drag_command(monkeypatch):
    monkeypatch.setattr(viewer_bridge, 'DragCommand', drag_command)


class FakeViewer:
    def __init__(self):
        self.closed = False
        self.drag = None
        self.stiffness_scale = 2.0
        self.show_cameras = False
        self.view_name = None
        self.frames = []

    def frame(self, data):
        self.frames.append(data)

    def close(self):
        self.closed = True


def bridge():
    node = MagicMock()
    publisher = MagicMock()
    node.create_publisher.return_value = publisher
    viewer = FakeViewer()
    return ViewerBridge(node, viewer, '/physics_sim/simulation_state', 1000.0), viewer, publisher


def test_physics_namespace():
    assert physics_namespace('/physics_sim/simulation_state') == '/physics_sim'
    assert physics_namespace('/simulation_state') == ''
    assert physics_namespace('simulation_state') == ''


def test_state_and_status_fill_the_viewer_data():
    b, _, _ = bridge()
    link = SimpleNamespace(name='base', pose=SimpleNamespace(
        position=xyz(0.5), orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)))
    msg = SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=12, nanosec=500_000_000)),
        objects=[SimpleNamespace(name='apple', urdf_path='/a.urdf', links=[link])],
        contacts=[SimpleNamespace(body_a='apple', body_b='floor')])
    b.on_state(msg)
    assert b.data.link_poses[('apple', 'base')] == ((0.5, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
    assert b.data.urdf_paths == {'apple': '/a.urdf'}
    assert len(b.data.contacts) == 1
    assert b.data.hud.sim_time == pytest.approx(12.5)

    b._on_status(SimpleNamespace(engine='pybullet', timestep=0.004, n_substeps=2,
                                 real_time_factor=0.9, step_rate=240.0, paused=False,
                                 static_bodies=['floor']))
    assert b.data.static_bodies == {'floor'}
    assert (b.data.hud.timestep, b.data.hud.n_substeps) == (0.004, 2)
    assert b.data.hud.real_time_factor == pytest.approx(0.9)


def test_drag_is_resent_every_frame_and_released_once():
    b, viewer, publisher = bridge()
    assert b.update_if_due(30.0) is not None
    publisher.publish.assert_not_called()  # no drag, nothing to send

    viewer.drag = DragState('apple', 'base', np.array([0.0, 0.0, 0.01]),
                            np.array([0.1, 0.2, 0.3]), np.array([1.0, 0, 0]))
    b._next_frame = 0.0
    b.update_if_due(30.0)
    b._next_frame = 0.0
    b.update_if_due(30.0)
    sent = publisher.publish.call_args.args[0]
    assert publisher.publish.call_count == 2
    assert sent.active and (sent.body, sent.link) == ('apple', 'base')
    assert (sent.target.x, sent.target.y, sent.target.z) == pytest.approx((0.1, 0.2, 0.3))
    assert sent.anchor.z == pytest.approx(0.01) and sent.stiffness_scale == 2.0

    viewer.drag = None
    b._next_frame = 0.0
    b.update_if_due(30.0)
    b._next_frame = 0.0
    b.update_if_due(30.0)
    assert publisher.publish.call_count == 3
    assert not publisher.publish.call_args.args[0].active


def test_closing_releases_the_drag_and_stops_frames():
    b, viewer, publisher = bridge()
    viewer.drag = SimpleNamespace(body='apple', link='base', anchor_local=np.zeros(3),
                                  target=np.ones(3))
    b.update_if_due(30.0)
    viewer.drag = None
    b.close()
    assert viewer.closed and not b.active
    assert not publisher.publish.call_args.args[0].active
    b._next_frame = 0.0
    assert b.update_if_due(30.0) is None


def test_a_failing_viewer_is_closed_and_releases_its_drag():
    b, viewer, publisher = bridge()
    viewer.drag = SimpleNamespace(body='apple', link='base', anchor_local=np.zeros(3),
                                  target=np.ones(3))
    b.update_if_due(30.0)

    def broken(data):
        raise RuntimeError('lost the window')

    viewer.frame = broken
    b._next_frame = 0.0
    assert b.update_if_due(30.0) is None
    assert not b.active
    assert not publisher.publish.call_args.args[0].active


def camera_source(calls):
    """Cameras whose image serial counts the reads; the pose only when asked."""
    def cameras(poses):
        calls.append(poses)
        pose = np.eye(4) * len(calls) if poses else None
        return {'front': CameraOverlay(name='front', frame_id='front_frame', pose=pose,
                                       width=4, height=3, fx=1.0, fy=1.0, cx=2.0, cy=1.5,
                                       serial=len(calls))}
    return cameras


def frame(b):
    b._next_frame = 0.0
    b.update_if_due(30.0)


def test_camera_poses_are_read_only_while_the_camera_overlay_is_on():
    viewer = FakeViewer()
    calls = []
    b = ViewerBridge(MagicMock(), viewer, '/physics_sim/simulation_state', 1000.0,
                     cameras=camera_source(calls))
    frame(b)
    # The list is read once without poses, so the views can be cycled.
    assert calls == [False] and list(b.data.cameras) == ['front']
    assert b.data.cameras['front'].pose is None
    frame(b)
    assert calls == [False]
    viewer.show_cameras = True
    frame(b)
    assert calls == [False, True]
    np.testing.assert_array_equal(b.data.cameras['front'].pose, np.eye(4) * 2)
    frame(b)
    assert calls == [False, True]  # the poses are rate-limited


def test_a_selected_view_shows_each_new_image_with_the_last_pose():
    viewer = FakeViewer()
    calls = []
    b = ViewerBridge(MagicMock(), viewer, '/physics_sim/simulation_state', 1000.0,
                     cameras=camera_source(calls))
    viewer.show_cameras = True
    frame(b)
    viewer.show_cameras = False
    viewer.view_name = 'front'
    frame(b)
    frame(b)
    assert calls == [True, False, False]
    assert b.data.cameras['front'].serial == 3
    np.testing.assert_array_equal(b.data.cameras['front'].pose, np.eye(4))


class Clock:
    """The bridge's clock; the viewer advances it by its frame time."""

    def __init__(self):
        self.now = 100.0

    def perf_counter(self):
        return self.now


class TimedViewer(FakeViewer):
    def __init__(self, clock):
        super().__init__()
        self.clock = clock
        self.frame_time = 0.01

    def frame(self, data):
        super().frame(data)
        self.clock.now += self.frame_time


def wait_for_frame(b, clock, step=0.01):
    """Seconds the main loop polls the bridge before it draws a frame."""
    start = clock.now
    while True:
        polled = clock.now
        if b.update_if_due(30.0) is not None:
            return polled - start
        clock.now += step
        assert clock.now - start < 60.0


def test_frames_that_block_on_the_display_are_spaced_out(monkeypatch):
    clock = Clock()
    monkeypatch.setattr(viewer_bridge, 'time', clock)
    viewer = TimedViewer(clock)
    node = MagicMock()
    b = ViewerBridge(node, viewer, '/physics_sim/simulation_state', 10.0)
    viewer.frame_time = 1.0  # the first frame can be slow (shaders)
    wait_for_frame(b, clock)
    viewer.frame_time = 0.01
    assert wait_for_frame(b, clock) < 0.1

    # A blanked screen: every frame waits for its 1 Hz vblank.
    viewer.frame_time = 0.9
    wait_for_frame(b, clock)
    gaps = [wait_for_frame(b, clock) for _ in range(5)]
    assert gaps == pytest.approx([2.0, 4.0, 8.0, 16.0, 16.0], abs=0.02)
    node.get_logger().warn.assert_called_once()

    # One fast frame (the window's queue drained) does not end the back-off.
    viewer.frame_time = 0.01
    wait_for_frame(b, clock)
    assert wait_for_frame(b, clock) == pytest.approx(0.1, abs=0.02)
    viewer.frame_time = 0.9
    wait_for_frame(b, clock)
    assert wait_for_frame(b, clock) == pytest.approx(16.0, abs=0.02)

    # The display is back: after 3 s without a blocked frame the rate is full.
    viewer.frame_time = 0.01
    gaps = [wait_for_frame(b, clock) for _ in range(40)]
    assert gaps[1:] == pytest.approx([0.1] * 39, abs=0.02)
    node.get_logger().info.assert_called_once()
    viewer.frame_time = 0.9
    wait_for_frame(b, clock)
    assert wait_for_frame(b, clock) == pytest.approx(2.0, abs=0.02)
