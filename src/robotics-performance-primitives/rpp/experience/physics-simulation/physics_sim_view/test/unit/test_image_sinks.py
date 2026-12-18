# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Tests of the image sinks, with the native module replaced by a fake."""

import sys
import types
from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np
import pytest

from psv_core import image_sinks


def cam(name='cam', color=True, depth=True):
    return SimpleNamespace(name=name, frame_id=f'{name}_frame', width=4, height=3,
                           fx=10.0, fy=11.0, cx=2.0, cy=1.5,
                           publish_color=color, publish_depth=depth)


def test_camera_info_matches_intrinsics():
    info = image_sinks.build_camera_info(cam())
    assert info.header.frame_id == 'cam_frame'
    assert (info.width, info.height) == (4, 3)
    assert list(info.k) == [10.0, 0.0, 2.0, 0.0, 11.0, 1.5, 0.0, 0.0, 1.0]
    assert list(info.p)[:4] == [10.0, 0.0, 2.0, 0.0]
    assert info.distortion_model == 'plumb_bob'


def test_depth_conversion_reuses_buffer_and_rounds_to_millimetres():
    buffers = {}
    depth = np.array([[0.5, 1.25], [2.0, 0.0]], dtype=np.float32)
    first = image_sinks.depth_to_millimetres(depth, buffers, 'cam')
    assert first.dtype == np.uint16
    assert first.tolist() == [[500, 1250], [2000, 0]]
    second = image_sinks.depth_to_millimetres(depth, buffers, 'cam')
    assert second is first


def test_unknown_transport_is_rejected():
    with pytest.raises(ValueError):
        image_sinks.create_image_sink(MagicMock(), 'carrier-pigeon')


def test_native_sink_forwards_frames_and_stamps(monkeypatch):
    fake = types.ModuleType('rpp_render_publisher')
    publisher = MagicMock()
    publisher.has_color_subscribers.return_value = True
    publisher.has_depth_subscribers.return_value = False
    fake.RenderImagePublisher = MagicMock(return_value=publisher)
    monkeypatch.setitem(sys.modules, 'rpp_render_publisher', fake)

    sink = image_sinks.NativeImageSink('node_images')
    sink.add_camera(cam())
    publisher.add_camera.assert_called_once_with(
        name='cam', frame_id='cam_frame', width=4, height=3,
        fx=10.0, fy=11.0, cx=2.0, cy=1.5, color=True, depth=True)
    assert sink.subscribers('cam') == (True, False)

    color = np.zeros((3, 4, 3), dtype=np.uint8)
    depth = np.full((3, 4), 0.25, dtype=np.float32)
    stamp = SimpleNamespace(sec=7, nanosec=9)
    sink.publish('cam', color, depth, stamp)
    publisher.publish_color.assert_called_once_with('cam', color, 7, 9)
    args = publisher.publish_depth.call_args.args
    assert args[0] == 'cam' and args[1].dtype == np.uint16
    assert args[1][0, 0] == 250 and (args[2], args[3]) == (7, 9)

    sink.publish('cam', None, None, stamp)
    assert publisher.publish_color.call_count == 1
    assert publisher.publish_depth.call_count == 1
