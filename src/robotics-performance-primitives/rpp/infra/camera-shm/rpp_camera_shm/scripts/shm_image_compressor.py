#!/usr/bin/env python3
# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Resize camera streams to compressed PNG messages.

``input_transport`` selects where the frames come from: ``shm`` reads the shared-memory slots
of a host-local producer, ``image`` subscribes to sensor_msgs/Image topics, and ``compressed``
subscribes to the compressed transport of those topics, which work across hosts. All paths
publish the same CompressedImage messages.
"""

from __future__ import annotations

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from cv_bridge import CvBridge
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image

try:
    from rpp_camera_shm.shm_subscriber import SharedMemoryFrameSubscriber
except ImportError:
    SharedMemoryFrameSubscriber = None

_DEFAULT_CAMERA_NAMES = ("front_yp", "back_yn", "front_yn", "back_yp")
_DEFAULT_REGION_TOPICS = tuple(
    f"/{name}/color/shm/region" for name in _DEFAULT_CAMERA_NAMES
)
_DEFAULT_FRAME_TOPICS = tuple(
    f"/{name}/color/shm/frame" for name in _DEFAULT_CAMERA_NAMES
)
_DEFAULT_OUTPUT_TOPICS = tuple(
    f"/{name}/color/image_raw_c/compressed" for name in _DEFAULT_CAMERA_NAMES
)
_DEFAULT_IMAGE_TOPICS = tuple(
    f"/{name}/color/image_raw" for name in _DEFAULT_CAMERA_NAMES
)
_INPUT_TRANSPORTS = ("shm", "image", "compressed")


def _shm_view_to_bgr(view: np.ndarray, pixel_format: str) -> np.ndarray:
    fmt = str(pixel_format).lower()
    view = np.asarray(view)
    if fmt in {"bgr", "bgr8"}:
        return np.ascontiguousarray(view)
    if fmt in {"rgb", "rgb8"}:
        return cv2.cvtColor(view, cv2.COLOR_RGB2BGR)
    if fmt in {"bgra", "bgra8"}:
        return cv2.cvtColor(view, cv2.COLOR_BGRA2BGR)
    if fmt in {"rgba", "rgba8"}:
        return cv2.cvtColor(view, cv2.COLOR_RGBA2BGR)
    if fmt in {"yuyv", "yuy2", "yuv422_yuy2", "yuv422"}:
        return cv2.cvtColor(view, cv2.COLOR_YUV2BGR_YUYV)
    if fmt == "uyvy":
        return cv2.cvtColor(view, cv2.COLOR_YUV2BGR_UYVY)
    if fmt == "nv12":
        return cv2.cvtColor(view, cv2.COLOR_YUV2BGR_NV12)
    raise ValueError(f"unsupported SHM pixel format {pixel_format!r}")


def _nearest_resize(image: np.ndarray, height: int, width: int) -> np.ndarray:
    source_height, source_width = image.shape[:2]
    if (source_height, source_width) == (height, width):
        return image
    y = np.round(np.linspace(0, source_height - 1, height)).astype(np.int64)
    x = np.round(np.linspace(0, source_width - 1, width)).astype(np.int64)
    return np.ascontiguousarray(image[y][:, x])


def _encode_png(image: np.ndarray, width: int, height: int, compression: int) -> bytes:
    resized = _nearest_resize(image, height, width)
    success, encoded = cv2.imencode(
        ".png", resized, [cv2.IMWRITE_PNG_COMPRESSION, compression]
    )
    if not success:
        raise RuntimeError("cv2.imencode failed for PNG")
    return encoded.tobytes()


class ShmImageCompressor(Node):
    """Map camera SHM frames and publish resized CompressedImage messages."""

    def __init__(self) -> None:
        super().__init__("shm_image_compressor")
        self.declare_parameter("input_transport", "shm")
        self.declare_parameter("image_topics", list(_DEFAULT_IMAGE_TOPICS))
        self.declare_parameter("camera_names", list(_DEFAULT_CAMERA_NAMES))
        self.declare_parameter("region_topics", list(_DEFAULT_REGION_TOPICS))
        self.declare_parameter("frame_topics", list(_DEFAULT_FRAME_TOPICS))
        self.declare_parameter("output_topics", list(_DEFAULT_OUTPUT_TOPICS))
        self.declare_parameter("output_width", 320)
        self.declare_parameter("output_height", 180)
        self.declare_parameter("png_compression", 3)

        names = tuple(str(value) for value in self.get_parameter("camera_names").value)
        regions = tuple(str(value) for value in self.get_parameter("region_topics").value)
        frames = tuple(str(value) for value in self.get_parameter("frame_topics").value)
        outputs = tuple(str(value) for value in self.get_parameter("output_topics").value)
        if not names or not (len(names) == len(regions) == len(frames) == len(outputs)):
            raise ValueError("camera parameter arrays must be non-empty and equal length")
        transport = str(self.get_parameter("input_transport").value)
        if transport not in _INPUT_TRANSPORTS:
            raise ValueError(f"input_transport must be one of {_INPUT_TRANSPORTS}")
        images = tuple(str(value) for value in self.get_parameter("image_topics").value)
        if transport == "image" and len(images) != len(names):
            raise ValueError("image_topics must have one topic per camera")

        self._output_width = int(self.get_parameter("output_width").value)
        self._output_height = int(self.get_parameter("output_height").value)
        self._png_compression = int(self.get_parameter("png_compression").value)
        if self._output_width < 1 or self._output_height < 1:
            raise ValueError("output dimensions must be positive")
        if not 0 <= self._png_compression <= 9:
            raise ValueError("png_compression must be in [0, 9]")

        self._shutting_down = False
        self._publishers = {
            name: self.create_publisher(CompressedImage, topic, 1)
            for name, topic in zip(names, outputs, strict=True)
        }
        self._subscribers = {}
        self._subscriptions = []
        self._transport = transport
        if transport == "shm":
            if SharedMemoryFrameSubscriber is None:
                raise RuntimeError(
                    "rpp_camera_shm.shm_subscriber is unavailable; source the workspace overlay"
                )
            for name, region, frame in zip(names, regions, frames, strict=True):
                self._subscribers[name] = SharedMemoryFrameSubscriber(
                    self,
                    region,
                    frame,
                    lambda metadata, view, name=name: self._on_frame(name, metadata, view),
                )
        elif transport == "compressed":
            for name, topic in zip(names, images, strict=True):
                self._subscriptions.append(self.create_subscription(
                    CompressedImage, f"{topic}/compressed",
                    lambda message, name=name: self._on_compressed(name, message),
                    qos_profile_sensor_data,
                ))
        else:
            self._bridge = CvBridge()
            for name, topic in zip(names, images, strict=True):
                self._subscriptions.append(self.create_subscription(
                    Image, topic,
                    lambda message, name=name: self._on_image(name, message),
                    qos_profile_sensor_data,
                ))
        self.get_logger().info(
            "%s image resizer ready: %s -> PNG %dx%d"
            % (transport, ", ".join(names), self._output_width, self._output_height)
        )

    def _on_image(self, name: str, message: Image) -> None:
        if self._shutting_down:
            return
        try:
            bgr = self._bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
            self._publish_png(name, message.header, np.asarray(bgr))
        except Exception as exc:
            self.get_logger().error(f"image resize failed for {name}: {exc}")

    def _on_compressed(self, name: str, message: CompressedImage) -> None:
        if self._shutting_down:
            return
        try:
            bgr = cv2.imdecode(np.frombuffer(message.data, dtype=np.uint8), cv2.IMREAD_COLOR)
            if bgr is None:
                raise ValueError("compressed frame does not decode")
            self._publish_png(name, message.header, bgr)
        except Exception as exc:
            self.get_logger().error(f"image resize failed for {name}: {exc}")

    def _publish_png(self, name: str, header, bgr: np.ndarray) -> None:
        output = CompressedImage()
        output.header = header
        output.format = "png"
        output.data = _encode_png(
            bgr,
            self._output_width,
            self._output_height,
            self._png_compression,
        )
        self._publishers[name].publish(output)

    def _on_frame(self, name: str, metadata, view: np.ndarray) -> None:
        if self._shutting_down:
            return
        pixel_format = self._subscribers[name].pixel_format
        if pixel_format is None:
            return
        try:
            message = CompressedImage()
            message.header = metadata.header
            message.format = "png"
            message.data = _encode_png(
                _shm_view_to_bgr(view, pixel_format),
                self._output_width,
                self._output_height,
                self._png_compression,
            )
            self._publishers[name].publish(message)
        except Exception as exc:
            self.get_logger().error(f"SHM resize failed for {name}: {exc}")

    def shutdown(self) -> None:
        if self._shutting_down:
            return
        self._shutting_down = True
        for subscriber in self._subscribers.values():
            subscriber.shutdown()
        self._subscribers.clear()

    def destroy_node(self):
        self.shutdown()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ShmImageCompressor()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        executor.shutdown()
        if rclpy.ok():
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
