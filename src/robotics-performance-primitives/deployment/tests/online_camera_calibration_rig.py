# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Synthetic camera rig for the online_camera_calibration acceptance tests.

The tests run the installed online_camera_calibration_node in a private ROS domain and
feed it rendered tag36h11 images, so they need a ROS 2 Jazzy environment with the
package installed (the rpp-calibration image). They are skipped without one.
"""

from contextlib import contextmanager
import os
from pathlib import Path
import random
import signal
import subprocess
import time

import pytest

CAMERAS = {'front_yn': 0, 'back_yn': 11, 'back_yp': 10}
BASE_FRAME = 'panda_umi_panda_base_link'
WIDTH, HEIGHT, CELL = 640, 480, 16
TAG_CODES = {0: 0x0000000D7E00984B, 10: 0x000000033EB19CA6, 11: 0x00000003F76EB0F8}
BIT_X = (1, 2, 3, 4, 5, 2, 3, 4, 3, 6, 6, 6, 6, 6, 5, 5, 5, 4,
         6, 5, 4, 3, 2, 5, 4, 3, 4, 1, 1, 1, 1, 1, 2, 2, 2, 3)
BIT_Y = (1, 1, 1, 1, 1, 2, 2, 2, 3, 1, 2, 3, 4, 5, 2, 3, 4, 3,
         6, 6, 6, 6, 6, 5, 5, 5, 4, 6, 5, 4, 3, 2, 5, 4, 3, 4)
TAGS = [
    {'id': 0, 'size_m': 0.216,
     'pose_in_base': {'translation_m': [0.265, 0.0, 0.004], 'quaternion_xyzw': [0, 1, 0, 0]}},
    {'id': 11, 'size_m': 0.128,
     'pose_in_base': {'translation_m': [0.0, -0.28, 0.012], 'quaternion_xyzw': [0, 1, 0, 0]}},
    {'id': 10, 'size_m': 0.128,
     'pose_in_base': {'translation_m': [0.0, 0.28, 0.012], 'quaternion_xyzw': [0, 1, 0, 0]}},
]


def require_online_camera_calibration() -> Path:
    """Return the installed package share directory, or skip the calling test module."""
    for module in ('rclpy', 'numpy', 'yaml', 'ament_index_python'):
        pytest.importorskip(module)
    from ament_index_python.packages import get_package_prefix, PackageNotFoundError
    try:
        prefix = Path(get_package_prefix('online_camera_calibration'))
    except PackageNotFoundError:
        pytest.skip('online_camera_calibration is not installed', allow_module_level=True)
    os.environ['ROS_DOMAIN_ID'] = str(random.randint(120, 199))
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    return prefix / 'share' / 'online_camera_calibration'


def rig_config(share: Path, directory: Path, **sections) -> Path:
    """Write the installed template configured for the rig, with section overrides."""
    import yaml
    config = yaml.safe_load((share / 'config' / 'online_camera_calibration.yaml').read_text())
    config['base_frame_id'] = BASE_FRAME
    config['fusion_policy'].update(window_capacity=30, window_duration_s=3.0, minimum_inliers=10)
    config['stability_policy']['minimum_valid_samples'] = 10
    config['input_policy']['dead_stream_timeout_s'] = 1.0
    config['cameras'] = [{
        'name': name, 'serial_number': f'synthetic-{index}',
        'color_topic': f'/{name}/color/image_raw',
        'color_info_topic': f'/{name}/color/camera_info',
        'optical_frame': f'{name}_color_optical_frame', 'link_frame': f'{name}_link',
        'expected_encoding': 'bgr8',
    } for index, name in enumerate(CAMERAS)]
    config['tags'] = TAGS
    for section, values in sections.items():
        config[section].update(values)
    path = directory / 'calibration.yaml'
    path.write_text(yaml.safe_dump(config, sort_keys=False))
    return path


@contextmanager
def calibration_node(config: Path):
    """Run online_camera_calibration_node with the config; yield the process.

    On exit the node is interrupted and its output is stored in `process.log`.
    """
    process = subprocess.Popen(
        ['ros2', 'run', 'online_camera_calibration', 'online_camera_calibration_node',
         '--ros-args', '-p', f'config:={config}'],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, start_new_session=True)
    try:
        yield process
    finally:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
        try:
            process.log = process.communicate(timeout=10)[0]
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.log = process.communicate()[0]


def tag_image(tag_id: int, offset_px: int):
    """Render one tag36h11 tag (128 px black border) on a white BGR image."""
    import numpy as np
    cells = np.zeros((8, 8), np.uint8)
    for bit, (x, y) in enumerate(zip(BIT_X, BIT_Y, strict=True)):
        cells[y, x] = 255 if TAG_CODES[tag_id] & (1 << (35 - bit)) else 0
    image = np.full((HEIGHT, WIDTH, 3), 255, np.uint8)
    pixels = np.repeat(np.repeat(cells, CELL, axis=0), CELL, axis=1)
    x, y = WIDTH // 2 - 64 + offset_px, HEIGHT // 2 - 64
    image[y:y + 128, x:x + 128] = pixels[:, :, None]
    return image.tobytes()


class CalibrationRig:
    """Publish the synthetic cameras and record what the calibration node publishes."""

    def __init__(self):
        import numpy as np
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import (DurabilityPolicy, QoSProfile, qos_profile_sensor_data,
                               ReliabilityPolicy)
        from diagnostic_msgs.msg import DiagnosticArray
        from sensor_msgs.msg import CameraInfo, Image
        from tf2_msgs.msg import TFMessage
        from tf2_ros import StaticTransformBroadcaster
        from visualization_msgs.msg import MarkerArray

        self._image_type, self._info_type = Image, CameraInfo
        self.context = Context()
        rclpy.init(context=self.context)
        self.node = rclpy.create_node('online_calibration_rig', context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.offset_px = 0
        self.tags_visible = True
        self.publishing = True
        self._blank = np.full((HEIGHT, WIDTH, 3), 255, np.uint8).tobytes()
        self._render()
        self.accepted = {}
        self.accepted_messages = 0
        self.observations = 0
        self.status_messages = 0
        self.status = {}
        self.markers = set()
        self.overlays = {}
        latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self._images = {name: self.node.create_publisher(Image, f'/{name}/color/image_raw',
                                                         qos_profile_sensor_data)
                        for name in CAMERAS}
        self._infos = {name: self.node.create_publisher(CameraInfo, f'/{name}/color/camera_info',
                                                        qos_profile_sensor_data)
                       for name in CAMERAS}
        self.node.create_subscription(TFMessage, '/tf_static', self._on_accepted, latched)
        self.node.create_subscription(TFMessage, '/tf', self._on_observation, 100)
        self.node.create_subscription(DiagnosticArray, '/online_camera_calibration/status',
                                      self._on_status, 50)
        self.node.create_subscription(
            MarkerArray, '/online_camera_calibration/reference_tags',
            lambda message: self.markers.update(marker.id for marker in message.markers), latched)
        self._broadcaster = StaticTransformBroadcaster(self.node)
        self._broadcaster.sendTransform([self._link_from_optical(name) for name in CAMERAS])
        self.node.create_timer(0.05, self._publish)

    def watch_overlays(self):
        """Subscribe to the debug overlays, which the node renders only for subscribers."""
        for name in CAMERAS:
            self.node.create_subscription(
                self._image_type, f'/online_camera_calibration/debug/{name}',
                lambda message, camera=name: self.overlays.__setitem__(camera, message), 2)

    def shift(self, offset_px: int):
        """Move the tag in every image, as if every camera moved."""
        self.offset_px = offset_px
        self._render()

    def spin_until(self, condition, timeout: float, label: str):
        """Spin until condition() holds; fail with the label and the statuses."""
        deadline = time.monotonic() + timeout
        while not condition():
            if time.monotonic() > deadline:
                raise AssertionError(f'{label}: status={self.messages()}')
            self.executor.spin_once(timeout_sec=0.02)

    def spin_for(self, seconds: float):
        """Spin for a fixed time."""
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.02)

    def messages(self) -> dict:
        """Return the latest status message of each camera."""
        return {name: self.status.get(name, {}).get('message') for name in CAMERAS}

    def all_in(self, state: str) -> bool:
        """Return whether every camera reports the state."""
        return all(message == state for message in self.messages().values())

    def close(self):
        """Destroy the node and its context."""
        self.executor.shutdown()
        self.node.destroy_node()
        self.context.try_shutdown()

    def _render(self):
        self._frames = {name: tag_image(tag, self.offset_px) for name, tag in CAMERAS.items()}

    def _link_from_optical(self, name):
        from geometry_msgs.msg import TransformStamped
        transform = TransformStamped()
        transform.header.frame_id = f'{name}_link'
        transform.child_frame_id = f'{name}_color_optical_frame'
        transform.transform.translation.x = 0.01
        transform.transform.rotation.x, transform.transform.rotation.y = -0.5, 0.5
        transform.transform.rotation.z, transform.transform.rotation.w = -0.5, 0.5
        return transform

    def _publish(self):
        if not self.publishing:
            return
        stamp = self.node.get_clock().now().to_msg()
        for name in CAMERAS:
            info = self._info_type()
            info.header.stamp = stamp
            info.header.frame_id = f'{name}_color_optical_frame'
            info.width, info.height = WIDTH, HEIGHT
            info.distortion_model = 'plumb_bob'
            info.d = [0.0] * 5
            info.k = [600.0, 0.0, 320.0, 0.0, 600.0, 240.0, 0.0, 0.0, 1.0]
            image = self._image_type()
            image.header = info.header
            image.width, image.height, image.encoding, image.step = WIDTH, HEIGHT, 'bgr8', WIDTH * 3
            image.data = self._frames[name] if self.tags_visible else self._blank
            self._infos[name].publish(info)
            self._images[name].publish(image)

    def _on_accepted(self, message):
        self.accepted_messages += 1
        for transform in message.transforms:
            if transform.header.frame_id == BASE_FRAME:
                self.accepted[transform.child_frame_id] = transform.transform

    def _on_observation(self, message):
        self.observations += any('_obs_' in t.child_frame_id for t in message.transforms)

    def _on_status(self, message):
        self.status_messages += 1
        for status in message.status:
            level = status.level
            self.status[status.name.split('/')[-1]] = {
                'message': status.message,
                'level': ord(level) if isinstance(level, bytes) else int(level),
                'values': {value.key: value.value for value in status.values}}
