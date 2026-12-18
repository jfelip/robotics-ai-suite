#!/usr/bin/env python3
# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Republish simulated rgb8 color images as bgra8, matching the camera capture format."""

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class ColorToBgra(Node):
    """Convert each ``<in>`` image to bgra8 on the matching ``<out>`` topic."""

    def __init__(self) -> None:
        """Create one converter per input/output topic pair."""
        super().__init__('sim_color_to_bgra')
        inputs = [t for t in self.declare_parameter('input_topics', ['']).value if t]
        outputs = [t for t in self.declare_parameter('output_topics', ['']).value if t]
        if not inputs or len(inputs) != len(outputs):
            raise ValueError('input_topics and output_topics must be equally long and non-empty')
        self._publishers_by_input = {}
        self._subscriptions_list = []
        for source, target in zip(inputs, outputs):
            publisher = self.create_publisher(Image, target, qos_profile_sensor_data)
            self._subscriptions_list.append(self.create_subscription(
                Image, source, lambda message, out=publisher: self._convert(message, out),
                qos_profile_sensor_data))

    def _convert(self, message: Image, publisher) -> None:
        if message.encoding != 'rgb8':
            self.get_logger().warning(
                f'Unsupported encoding {message.encoding}', throttle_duration_sec=10.0)
            return
        rgb = np.frombuffer(message.data, np.uint8).reshape(message.height, message.width, 3)
        bgra = np.empty((message.height, message.width, 4), np.uint8)
        bgra[..., 0] = rgb[..., 2]
        bgra[..., 1] = rgb[..., 1]
        bgra[..., 2] = rgb[..., 0]
        bgra[..., 3] = 255
        output = Image()
        output.header = message.header
        output.height, output.width = message.height, message.width
        output.encoding = 'bgra8'
        output.is_bigendian = message.is_bigendian
        output.step = message.width * 4
        output.data = bgra.tobytes()
        publisher.publish(output)


def main() -> None:
    """Run the converter until shutdown."""
    rclpy.init()
    rclpy.spin(ColorToBgra())


if __name__ == '__main__':
    main()
