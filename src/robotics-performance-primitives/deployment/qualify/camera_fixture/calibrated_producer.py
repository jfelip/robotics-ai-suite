# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Generate tag images and moving robot joints, but never accepted camera TF."""

import numpy as np
import rclpy
from sensor_msgs.msg import Image, JointState
from rclpy.qos import qos_profile_sensor_data
from std_srvs.srv import SetBool

from patterns import CALIBRATION_CAMERAS as CAMERAS, HEIGHT, WIDTH
from producer import Producer


def tag_image(offset=0):
    """Render tag36h11 ID 0 using the upstream family's bit placement."""
    bit_x = (1, 2, 3, 4, 5, 2, 3, 4, 3, 6, 6, 6, 6, 6, 5, 5, 5, 4,
             6, 5, 4, 3, 2, 5, 4, 3, 4, 1, 1, 1, 1, 1, 2, 2, 2, 3)
    bit_y = (1, 1, 1, 1, 1, 2, 2, 2, 3, 1, 2, 3, 4, 5, 2, 3, 4, 3,
             6, 6, 6, 6, 6, 5, 5, 5, 4, 6, 5, 4, 3, 2, 5, 4, 3, 4)
    cells = np.zeros((8, 8), np.uint8)
    code = 0xD7E00984B
    for bit, (x, y) in enumerate(zip(bit_x, bit_y)):
        cells[y, x] = 255 if code & (1 << (35 - bit)) else 0
    image = np.full((HEIGHT, WIDTH, 3), 255, np.uint8)
    pixels = np.repeat(np.repeat(cells, 16, axis=0), 16, axis=1)
    x, y = WIDTH // 2 - 64 + offset, HEIGHT // 2 - 64
    image[y:y + 128, x:x + 128] = pixels[:, :, None]
    return image


class CalibratedProducer(Producer):
    def __init__(self):
        super().__init__(calibrated=True, cameras=CAMERAS)
        self.tags = True
        self.joints = True
        self.shifted = False
        self.camera_moved = False
        self.tag_publishers = {
            name: self.create_publisher(Image, f"/{name}/color/image_raw", qos_profile_sensor_data)
            for name in CAMERAS
        }
        self.joint_publisher = self.create_publisher(JointState, "/fixture/joints", qos_profile_sensor_data)
        for field in ("tags", "joints", "shifted", "camera_moved"):
            self.create_service(SetBool, f"/fixture/{field}", self.toggle(field))
        self.create_timer(0.1, self.publish_auxiliary)

    def publish_auxiliary(self):
        now = self.get_clock().now().to_msg()
        if self.joints:
            joint = JointState(name=["slide"], position=[0.15 if self.shifted else 0.0])
            joint.header.stamp = now
            self.joint_publisher.publish(joint)
        for index, camera in enumerate(CAMERAS):
            image = tag_image(offset=-16 * index + (32 if self.camera_moved else 0)) if self.tags else np.full(
                (HEIGHT, WIDTH, 3), 255, np.uint8,
            )
            message = Image(height=HEIGHT, width=WIDTH, encoding="bgr8", step=WIDTH * 3)
            message.header.stamp = now
            message.header.frame_id = f"{camera}_color_optical_frame"
            message.data = image.tobytes()
            self.tag_publishers[camera].publish(message)


def main():
    rclpy.init()
    node = CalibratedProducer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
