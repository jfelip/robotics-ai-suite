#!/usr/bin/env python3
# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Resize a camera image and publish a compact PNG CompressedImage.

``input_format`` is ``image`` for a sensor_msgs/Image topic, or ``compressed`` for the compressed
transport of that topic, which is decoded first.
"""

from __future__ import annotations

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image


class ImageResizeCompressor(Node):
    def __init__(self) -> None:
        super().__init__("image_resize_compressor")
        self.declare_parameter("input_topic", "/image_raw")
        self.declare_parameter("output_topic", "/image_raw_c/compressed")
        self.declare_parameter("output_width", 320)
        self.declare_parameter("output_height", 180)
        self.declare_parameter("png_compression", 3)
        self.declare_parameter("input_format", "image")

        self._input_topic = str(self.get_parameter("input_topic").value)
        self._output_topic = str(self.get_parameter("output_topic").value)
        self._width = int(self.get_parameter("output_width").value)
        self._height = int(self.get_parameter("output_height").value)
        self._compression = int(self.get_parameter("png_compression").value)
        self._input_format = str(self.get_parameter("input_format").value)
        if self._input_format not in ("image", "compressed"):
            raise ValueError("input_format must be image or compressed")
        if self._width < 1 or self._height < 1:
            raise ValueError("output dimensions must be positive")
        if not 0 <= self._compression <= 9:
            raise ValueError("png_compression must be in [0, 9]")

        self._bridge = CvBridge()
        self._publisher = self.create_publisher(CompressedImage, self._output_topic, 1)
        if self._input_format == "compressed":
            self._subscription = self.create_subscription(
                CompressedImage, f"{self._input_topic}/compressed", self._on_compressed,
                qos_profile_sensor_data,
            )
        else:
            self._subscription = self.create_subscription(
                Image, self._input_topic, self._on_image, qos_profile_sensor_data
            )
        self.get_logger().info(
            f"Image resizer ready: {self._input_topic} -> {self._output_topic} "
            f"PNG {self._width}x{self._height}"
        )

    def _on_image(self, message: Image) -> None:
        try:
            bgr = self._bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
            self._publish_png(message.header, np.asarray(bgr))
        except Exception as exc:
            self.get_logger().error(f"Image resize failed: {exc}")

    def _on_compressed(self, message: CompressedImage) -> None:
        try:
            bgr = cv2.imdecode(np.frombuffer(message.data, dtype=np.uint8), cv2.IMREAD_COLOR)
            if bgr is None:
                raise ValueError("compressed frame does not decode")
            self._publish_png(message.header, bgr)
        except Exception as exc:
            self.get_logger().error(f"Image resize failed: {exc}")

    def _publish_png(self, header, bgr: np.ndarray) -> None:
        resized = cv2.resize(bgr, (self._width, self._height), interpolation=cv2.INTER_AREA)
        success, encoded = cv2.imencode(
            ".png",
            resized,
            [cv2.IMWRITE_PNG_COMPRESSION, self._compression],
        )
        if not success:
            raise RuntimeError("cv2.imencode failed for PNG")
        output = CompressedImage()
        output.header = header
        output.format = "png"
        output.data = encoded.tobytes()
        self._publisher.publish(output)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ImageResizeCompressor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
