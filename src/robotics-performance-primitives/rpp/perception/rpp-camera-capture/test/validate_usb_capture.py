#!/usr/bin/env python3
# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Opt-in live USB test. Owns only the capture/compressor processes it starts."""

import argparse
from collections import defaultdict
import json
from pathlib import Path
import signal
import subprocess
import tempfile
import time

from ament_index_python.packages import get_package_prefix
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rpp_camera_msgs.msg import SharedMemoryRegion
from rpp_camera_shm.shm_subscriber import SharedMemoryFrameSubscriber
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
import yaml

MIN_FPS_RATIO = 0.8
MAX_STAMP_AGE_NS = 2_000_000_000
NS_PER_SECOND = 1_000_000_000
STARTUP_TIMEOUT_S = 60.0
WARMUP_SECONDS = 3.0


def stop(process: subprocess.Popen | None) -> None:
    """Stop only a process started by this test."""
    if process is not None and process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=15)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=5)


class Probe(Node):
    """Validate real frames using the production SHM subscriber."""

    def __init__(self, config: dict) -> None:
        super().__init__('usb_capture_probe')
        self.samples: dict[str, list[tuple[float, int, str, str]]] = defaultdict(list)
        self.regions: dict[str, SharedMemoryRegion] = {}
        self.infos: dict[str, CameraInfo] = {}
        self.raw: dict[str, Image] = {}
        self.compressed: dict[str, CompressedImage] = {}
        self.readers: list[SharedMemoryFrameSubscriber] = []
        self.subscriptions_owned = []
        self.profiles: dict[str, tuple[int, int, int, bool]] = {}
        region_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for role in config['camera_names']:
            camera = config['cameras'][role]
            prefix = '/d405/d405' if role == 'wrist' else '/' + role
            width, height, fps = map(int, camera['color_profile'].split('x'))
            suffixes = ['color']
            if camera.get('enable_depth', role != 'wrist'):
                suffixes.append('aligned_depth_to_color')
            for suffix in suffixes:
                base = prefix + '/' + suffix
                depth = suffix != 'color'
                depth_profile = camera.get('depth_profile', camera['color_profile'])
                rate = int(depth_profile.split('x')[-1]) if depth else fps
                self.profiles[base] = (width, height, rate, depth)
                self.subscriptions_owned.append(self.create_subscription(
                    SharedMemoryRegion,
                    base + '/shm/region',
                    lambda message, base=base: self.regions.__setitem__(base, message),
                    region_qos,
                ))
                self.subscriptions_owned.append(self.create_subscription(
                    CameraInfo,
                    base + '/camera_info',
                    lambda message, base=base: self.infos.__setitem__(base, message),
                    qos_profile_sensor_data,
                ))
                self.readers.append(SharedMemoryFrameSubscriber(
                    self,
                    base + '/shm/region',
                    base + '/shm/frame',
                    lambda metadata, view, base=base: self.frame(base, metadata, view),
                ))
            self.subscriptions_owned.append(self.create_subscription(
                Image,
                prefix + '/color/image_raw',
                lambda message, prefix=prefix: self.raw.__setitem__(prefix, message),
                qos_profile_sensor_data,
            ))
            self.subscriptions_owned.append(self.create_subscription(
                CompressedImage,
                prefix + '/color/image_raw_c/compressed',
                lambda message, prefix=prefix: self.compressed.__setitem__(prefix, message),
                1,
            ))

    def frame(self, base: str, metadata, view: np.ndarray) -> None:
        """Check layout and retain metadata, never a borrowed ring view."""
        width, height, _, depth = self.profiles[base]
        assert view.shape == ((height, width) if depth else (height, width, 4)), (
            base,
            view.shape,
        )
        assert view.dtype == (np.uint16 if depth else np.uint8), (base, view.dtype)
        stamp = metadata.header.stamp.sec * NS_PER_SECOND + metadata.header.stamp.nanosec
        assert 0 <= self.get_clock().now().nanoseconds - stamp < MAX_STAMP_AGE_NS, base
        self.samples[base].append((
            time.monotonic(),
            stamp,
            metadata.region_id,
            metadata.header.frame_id,
        ))

    def validate(self, duration: float) -> dict[str, float]:
        """Require at least 80% of configured FPS on every stream."""
        self.samples.clear()
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        result: dict[str, float] = {}
        for base, (width, height, fps, depth) in self.profiles.items():
            samples = self.samples[base]
            assert len(samples) >= duration * fps * MIN_FPS_RATIO, (
                base,
                len(samples),
                duration,
                fps,
            )
            region = self.regions[base]
            assert (region.width, region.height) == (width, height)
            assert region.stride == width * (2 if depth else 4)
            assert region.pixel_format == ('mono16' if depth else 'bgra8')
            assert all(sample[2] == region.region_id for sample in samples)
            info = self.infos[base]
            assert (info.width, info.height) == (width, height)
            assert info.k[0] > 0 and info.k[4] > 0
            assert info.header.frame_id == samples[-1][3]
            result[base] = round(len(samples) / duration, 2)
            if depth:
                color_base = base.replace('aligned_depth_to_color', 'color')
                color_stamps = {sample[1] for sample in self.samples[color_base]}
                matched = sum(sample[1] in color_stamps for sample in samples)
                assert matched >= len(samples) * MIN_FPS_RATIO
            else:
                prefix = base.removesuffix('/color')
                raw = self.raw[prefix]
                assert (raw.width, raw.height, raw.encoding) == (width, height, 'bgra8')
                compressed = self.compressed[prefix]
                decoded = cv2.imdecode(
                    np.frombuffer(compressed.data, dtype=np.uint8),
                    cv2.IMREAD_COLOR,
                )
                assert decoded is not None and decoded.shape == (180, 320, 3), prefix
                assert compressed.header.frame_id == info.header.frame_id
        return result

    def destroy_node(self) -> bool:
        """Release mapped regions before destroying ROS subscriptions."""
        for reader in self.readers:
            reader.shutdown()
        return super().destroy_node()


def main() -> None:
    """Run isolated capture, downstream compression, and optional restart."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--node', type=Path, required=True)
    parser.add_argument('--duration', type=float, default=10.0)
    parser.add_argument('--restart', action='store_true')
    args = parser.parse_args()
    config = yaml.safe_load(args.config.read_text(encoding='utf-8'))['/**']['ros__parameters']
    rclpy.init()
    probe = None
    process = None
    compressor = None
    try:
        with tempfile.TemporaryDirectory(prefix='usb-test-') as directory:
            log_path = Path(directory) / 'capture.log'
            with log_path.open('w', encoding='utf-8') as log:
                command = [
                    str(args.node),
                    '--ros-args',
                    '--params-file',
                    str(args.config),
                    '-p',
                    'socket_dir:=' + directory,
                ]

                def start() -> subprocess.Popen:
                    child = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
                    deadline = time.monotonic() + STARTUP_TIMEOUT_S
                    ready = False
                    try:
                        while time.monotonic() < deadline:
                            if child.poll() is not None:
                                raise RuntimeError(
                                    f'Capture exited {child.returncode}:\n{log_path.read_text()}',
                                )
                            output = log_path.read_text()
                            if all(
                                f"serial={config['cameras'][role]['serial']} ready" in output
                                for role in config['camera_names']
                            ):
                                time.sleep(1)
                                ready = True
                                return child
                            time.sleep(0.2)
                        raise RuntimeError(f'Startup timeout:\n{log_path.read_text()}')
                    finally:
                        if not ready:
                            stop(child)

                try:
                    process = start()
                    prefixes = [
                        '/d405/d405' if role == 'wrist' else '/' + role
                        for role in config['camera_names']
                    ]
                    executable = Path(get_package_prefix('rpp_camera_shm')).joinpath(
                        'lib/rpp_camera_shm/shm_image_compressor',
                    )
                    compressor_args = [str(executable), '--ros-args']
                    for key, value in {
                        'camera_names': config['camera_names'],
                        'region_topics': [prefix + '/color/shm/region' for prefix in prefixes],
                        'frame_topics': [prefix + '/color/shm/frame' for prefix in prefixes],
                        'output_topics': [
                            prefix + '/color/image_raw_c/compressed' for prefix in prefixes
                        ],
                    }.items():
                        compressor_args += ['-p', key + ':=' + json.dumps(value)]
                    compressor = subprocess.Popen(
                        compressor_args, stdout=log, stderr=subprocess.STDOUT,
                    )
                    probe = Probe(config)
                    warmup = time.monotonic() + WARMUP_SECONDS
                    while time.monotonic() < warmup:
                        rclpy.spin_once(probe, timeout_sec=0.1)
                    print(json.dumps({'rates_hz': probe.validate(args.duration)}, sort_keys=True))
                    if args.restart:
                        old_regions = {
                            base: region.region_id for base, region in probe.regions.items()
                        }
                        stop(process)
                        log.seek(0)
                        log.truncate()
                        process = start()
                        warmup = time.monotonic() + WARMUP_SECONDS
                        while time.monotonic() < warmup:
                            rclpy.spin_once(probe, timeout_sec=0.1)
                        print(json.dumps(
                            {'restart_rates_hz': probe.validate(args.duration)},
                            sort_keys=True,
                        ))
                        assert all(
                            probe.regions[base].region_id != old
                            for base, old in old_regions.items()
                        )
                    assert process.poll() is None
                    assert compressor.poll() is None
                except (AssertionError, RuntimeError):
                    print(log_path.read_text())
                    raise
                finally:
                    stop(compressor)
                    stop(process)
    finally:
        if probe is not None:
            probe.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
