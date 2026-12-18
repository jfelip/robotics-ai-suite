# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""The native publisher serves raw and compressed frames on one image_transport publisher."""

import time

import numpy as np
import pytest
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image

rpp = pytest.importorskip('rpp_render_publisher')

WIDTH, HEIGHT = 16, 12


@pytest.fixture(scope='module', autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def spin_until(node, predicate, timeout=10.0):
    deadline = time.time() + timeout
    while time.time() < deadline and not predicate():
        rclpy.spin_once(node, timeout_sec=0.05)
    return predicate()


def test_frames_arrive_unchanged():
    pub = rpp.RenderImagePublisher('test_native_publisher')
    pub.add_camera('test_cam', 'test_frame', WIDTH, HEIGHT, 10.0, 10.0, 8.0, 6.0,
                   color=True, depth=True)
    node = Node('test_native_subscriber')
    got = {}
    node.create_subscription(Image, '/test_cam/color/image_raw',
                             lambda m: got.setdefault('color', m), 10)
    node.create_subscription(Image, '/test_cam/depth/image_raw',
                             lambda m: got.setdefault('depth', m), 10)
    info = {}
    node.create_subscription(CameraInfo, '/test_cam/color/camera_info',
                             lambda m: info.setdefault('color', m), 10)
    assert spin_until(node, lambda: pub.has_color_subscribers('test_cam')
                      and pub.has_depth_subscribers('test_cam'))

    color = np.random.default_rng(0).integers(0, 255, (HEIGHT, WIDTH, 3), dtype=np.uint8)
    depth = np.arange(HEIGHT * WIDTH, dtype=np.uint16).reshape(HEIGHT, WIDTH) * 7
    deadline = time.time() + 10.0
    while time.time() < deadline and not ('color' in got and 'depth' in got and 'color' in info):
        pub.publish_color('test_cam', color, 12, 345)
        pub.publish_depth('test_cam', depth, 12, 345)
        rclpy.spin_once(node, timeout_sec=0.05)
    assert 'color' in got and 'depth' in got and 'color' in info

    received_color = np.frombuffer(bytes(got['color'].data), dtype=np.uint8).reshape(
        HEIGHT, WIDTH, 3)
    received_depth = np.frombuffer(bytes(got['depth'].data), dtype=np.uint16).reshape(
        HEIGHT, WIDTH)
    np.testing.assert_array_equal(received_color, color)
    np.testing.assert_array_equal(received_depth, depth)
    assert got['color'].encoding == 'rgb8'
    assert got['depth'].encoding == '16UC1'
    assert got['color'].header.frame_id == 'test_frame'
    assert got['color'].header.stamp.sec == 12
    assert got['color'].header.stamp.nanosec == 345
    assert list(info['color'].k) == [10.0, 0.0, 8.0, 0.0, 10.0, 6.0, 0.0, 0.0, 1.0]
    assert info['color'].distortion_model == 'plumb_bob'
    node.destroy_node()
    pub = None


def test_wrong_size_is_rejected():
    pub = rpp.RenderImagePublisher('test_native_publisher_size')
    pub.add_camera('size_cam', 'size_frame', WIDTH, HEIGHT, 10.0, 10.0, 8.0, 6.0,
                   color=True, depth=False)
    with pytest.raises(ValueError):
        pub.publish_color('size_cam', np.zeros((HEIGHT, WIDTH), dtype=np.uint8), 0, 0)
    with pytest.raises(IndexError):
        pub.publish_color('unknown_cam', np.zeros((HEIGHT, WIDTH, 3), dtype=np.uint8), 0, 0)


def test_compressed_frames_decode_to_the_source():
    import cv2
    from sensor_msgs.msg import CompressedImage

    pub = rpp.RenderImagePublisher(
        'test_native_compressed', '/test_sim', 90, 3,
        color_transport='compressed', depth_transport='compressedDepth', depth_format='rvl')
    pub.add_camera('ctest', 'ctest_frame', 32, 24, 10.0, 10.0, 16.0, 12.0,
                   color=True, depth=True)
    node = Node('test_native_compressed_subscriber')
    got = {}
    node.create_subscription(CompressedImage, '/test_sim/ctest/color/image_raw/compressed',
                             lambda m: got.setdefault('color', m), 10)
    node.create_subscription(CompressedImage, '/test_sim/ctest/depth/image_raw/compressedDepth',
                             lambda m: got.setdefault('depth', m), 10)
    assert spin_until(node, lambda: pub.has_color_subscribers('ctest')
                      and pub.has_depth_subscribers('ctest'))

    color = np.zeros((24, 32, 3), dtype=np.uint8)
    color[:, :16] = (200, 40, 40)
    color[:, 16:] = (30, 180, 60)
    depth = np.full((24, 32), 1234, dtype=np.uint16)
    deadline = time.time() + 15.0
    while time.time() < deadline and not ('color' in got and 'depth' in got):
        pub.publish_color('ctest', color, 3, 4)
        pub.publish_depth('ctest', depth, 3, 4)
        rclpy.spin_once(node, timeout_sec=0.05)
    assert 'color' in got and 'depth' in got

    decoded_color = cv2.imdecode(np.frombuffer(bytes(got['color'].data), dtype=np.uint8),
                                 cv2.IMREAD_COLOR)
    decoded_color = cv2.cvtColor(decoded_color, cv2.COLOR_BGR2RGB)
    assert decoded_color.shape == color.shape
    assert np.abs(decoded_color.astype(int) - color.astype(int)).mean() < 4.0
    assert got['color'].format.startswith('rgb8') or got['color'].format.startswith('bgr8')

    assert 'rvl' in got['depth'].format
    assert len(bytes(got['depth'].data)) > 12
    node.destroy_node()


def test_each_stream_advertises_only_its_selected_transport():
    pub = rpp.RenderImagePublisher(
        'test_native_plugins', '/test_plugins', 80, 3,
        color_transport='compressed', depth_transport='raw')
    pub.add_camera('pcam', 'pcam_frame', WIDTH, HEIGHT, 10.0, 10.0, 8.0, 6.0,
                   color=True, depth=True)
    node = Node('test_native_plugins_subscriber')
    expected = {'/test_plugins/pcam/color/image_raw/compressed',
                '/test_plugins/pcam/depth/image_raw'}
    forbidden = {'/test_plugins/pcam/color/image_raw',
                 '/test_plugins/pcam/depth/image_raw/compressed',
                 '/test_plugins/pcam/depth/image_raw/compressedDepth'}

    def topics():
        return {name for name, _ in node.get_topic_names_and_types()}

    assert spin_until(node, lambda: expected <= topics())
    assert not forbidden & topics()
    node.destroy_node()
