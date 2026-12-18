# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Where the render node sends its camera images.

A sink owns the ROS publishers of the color and depth streams of each camera.
The render node only renders and hands over numpy frames, so the transport can
change without touching the render path:

- ``RclpyImageSink`` publishes with rclpy (the default).
- ``NativeImageSink`` publishes with the ``rpp_render_publisher`` package, an
  rclcpp module in the same process. It keeps the same topics, QoS and
  CameraInfo contents, and releases the GIL while it publishes.
"""

from abc import ABC, abstractmethod
from typing import Any, Optional, Tuple

import numpy as np
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Header

DEPTH_QUEUE_DEPTH = 10
TRANSPORTS = ('rclpy', 'native')


def build_camera_info(cam_config: Any) -> CameraInfo:
    """Return the CameraInfo of a camera; intrinsics do not change while it runs."""
    msg = CameraInfo()
    msg.header = Header()
    msg.header.frame_id = cam_config.frame_id
    msg.width = int(cam_config.width)
    msg.height = int(cam_config.height)
    fx, fy = float(cam_config.fx), float(cam_config.fy)
    cx, cy = float(cam_config.cx), float(cam_config.cy)
    msg.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
    msg.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
    msg.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    msg.distortion_model = 'plumb_bob'
    msg.d = [0.0, 0.0, 0.0, 0.0, 0.0]
    return msg


def depth_to_millimetres(depth: np.ndarray, buffers: dict, name: str) -> np.ndarray:
    """Convert metres to a reused uint16 buffer of millimetres."""
    h, w = depth.shape[:2]
    buf = buffers.get(name)
    if buf is None or buf.shape != (h, w):
        buf = np.empty((h, w), dtype=np.uint16)
        buffers[name] = buf
    np.multiply(depth, 1000.0, out=buf, casting='unsafe')
    return buf


class ImageSink(ABC):
    """Publishes the images of the simulated cameras."""

    @abstractmethod
    def add_camera(self, cam_config: Any) -> None:
        """Create the streams of one camera from its configuration."""

    @abstractmethod
    def subscribers(self, cam_name: str) -> Tuple[bool, bool]:
        """Return (color has subscribers, depth has subscribers)."""

    @abstractmethod
    def publish(self, cam_name: str, color: Optional[np.ndarray],
                depth: Optional[np.ndarray], stamp: Any) -> None:
        """Publish one frame; None leaves a stream out. ``stamp`` is a builtin Time."""

    def close(self) -> None:
        """Release the transport."""


class RclpyImageSink(ImageSink):
    """Publishes the images with rclpy publishers."""

    def __init__(self, node: Any) -> None:
        self._node = node
        self._color_pubs: dict = {}
        self._color_info_pubs: dict = {}
        self._depth_pubs: dict = {}
        self._depth_info_pubs: dict = {}
        self._color_msgs: dict = {}
        self._depth_msgs: dict = {}
        self._depth_mm: dict = {}
        self._camera_info: dict = {}

    def add_camera(self, cam_config: Any) -> None:
        name = cam_config.name
        base = f'/{name}'
        if cam_config.publish_color:
            self._color_pubs[name] = self._node.create_publisher(
                Image, f'{base}/color/image_raw', DEPTH_QUEUE_DEPTH)
            self._color_info_pubs[name] = self._node.create_publisher(
                CameraInfo, f'{base}/color/camera_info', DEPTH_QUEUE_DEPTH)
            msg = Image()
            msg.height = cam_config.height
            msg.width = cam_config.width
            msg.encoding = 'rgb8'
            msg.step = cam_config.width * 3
            msg.is_bigendian = 0
            msg.header.frame_id = cam_config.frame_id
            self._color_msgs[name] = msg
        if cam_config.publish_depth:
            self._depth_pubs[name] = self._node.create_publisher(
                Image, f'{base}/depth/image_raw', DEPTH_QUEUE_DEPTH)
            self._depth_info_pubs[name] = self._node.create_publisher(
                CameraInfo, f'{base}/depth/camera_info', DEPTH_QUEUE_DEPTH)
            msg = Image()
            msg.height = cam_config.height
            msg.width = cam_config.width
            msg.encoding = '16UC1'
            msg.step = cam_config.width * 2
            msg.is_bigendian = 0
            msg.header.frame_id = cam_config.frame_id
            self._depth_msgs[name] = msg
        self._camera_info[name] = build_camera_info(cam_config)

    def subscribers(self, cam_name: str) -> Tuple[bool, bool]:
        has_color = (cam_name in self._color_pubs
                     and self._color_pubs[cam_name].get_subscription_count() > 0)
        has_depth = (cam_name in self._depth_pubs
                     and self._depth_pubs[cam_name].get_subscription_count() > 0)
        return has_color, has_depth

    def publish(self, cam_name: str, color: Optional[np.ndarray],
                depth: Optional[np.ndarray], stamp: Any) -> None:
        if color is not None and cam_name in self._color_pubs:
            # tobytes() copies the frame; the message is reused across frames.
            msg = self._color_msgs[cam_name]
            msg.data = color.tobytes()
            msg.header.stamp = stamp
            self._color_pubs[cam_name].publish(msg)
            info = self._camera_info[cam_name]
            info.header.stamp = stamp
            self._color_info_pubs[cam_name].publish(info)
        if depth is not None and cam_name in self._depth_pubs:
            mm = depth_to_millimetres(depth, self._depth_mm, cam_name)
            msg = self._depth_msgs[cam_name]
            msg.data = mm.tobytes()
            msg.header.stamp = stamp
            self._depth_pubs[cam_name].publish(msg)
            info = self._camera_info[cam_name]
            info.header.stamp = stamp
            self._depth_info_pubs[cam_name].publish(info)


class NativeImageSink(ImageSink):
    """Publishes the images with the rclcpp module ``rpp_render_publisher``.

    Each stream advertises only its configured image_transport plugin:
    ``color_transport`` (``raw`` or ``compressed``) and ``depth_transport``
    (``raw`` or ``compressedDepth`` using ``depth_format``, default ``rvl``).
    """

    def __init__(
        self,
        node_name: str,
        jpeg_quality: int = 80,
        png_level: int = 3,
        color_transport: str = 'raw',
        depth_transport: str = 'raw',
        depth_format: str = 'rvl',
    ) -> None:
        # Imported here, so that the rclpy transport works without the package.
        try:
            from rpp_render_publisher import RenderImagePublisher
        except ImportError as exc:
            raise ImportError(
                "Native image transport requires the optional 'rpp_render_publisher' package; "
                "build/install it or select transport='rclpy'."
            ) from exc
        self._publisher = RenderImagePublisher(
            node_name,
            '',
            jpeg_quality,
            png_level,
            color_transport=color_transport,
            depth_transport=depth_transport,
            depth_format=depth_format,
        )
        self._depth_mm: dict = {}

    def add_camera(self, cam_config: Any) -> None:
        self._publisher.add_camera(
            name=cam_config.name,
            frame_id=cam_config.frame_id,
            width=int(cam_config.width),
            height=int(cam_config.height),
            fx=float(cam_config.fx),
            fy=float(cam_config.fy),
            cx=float(cam_config.cx),
            cy=float(cam_config.cy),
            color=bool(cam_config.publish_color),
            depth=bool(cam_config.publish_depth),
        )

    def subscribers(self, cam_name: str) -> Tuple[bool, bool]:
        return (self._publisher.has_color_subscribers(cam_name),
                self._publisher.has_depth_subscribers(cam_name))

    def publish(self, cam_name: str, color: Optional[np.ndarray],
                depth: Optional[np.ndarray], stamp: Any) -> None:
        if color is not None:
            self._publisher.publish_color(cam_name, color, stamp.sec, stamp.nanosec)
        if depth is not None:
            mm = depth_to_millimetres(depth, self._depth_mm, cam_name)
            self._publisher.publish_depth(cam_name, mm, stamp.sec, stamp.nanosec)


def create_image_sink(
    node: Any,
    transport: str,
    color_transport: str = 'raw',
    depth_transport: str = 'raw',
    depth_format: str = 'rvl',
) -> ImageSink:
    """Create the sink of a render node for the chosen transport."""
    if transport == 'rclpy':
        return RclpyImageSink(node)
    if transport == 'native':
        return NativeImageSink(
            f'{node.get_name()}_images',
            color_transport=color_transport,
            depth_transport=depth_transport,
            depth_format=depth_format,
        )
    raise ValueError(f"unknown image transport '{transport}'; expected one of {TRANSPORTS}")
