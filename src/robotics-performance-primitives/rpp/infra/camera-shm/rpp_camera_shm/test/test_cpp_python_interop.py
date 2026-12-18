# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Exercise the installed C++ producer with the Python SHM subscriber."""

import os
import signal
import subprocess
import time

import numpy as np
import rclpy
from rpp_camera_shm.shm_subscriber import SharedMemoryFrameSubscriber


def test_cpp_python_late_subscription_and_restart(tmp_path):
    rclpy.init()
    node = rclpy.create_node("python_transport_test")
    process = None
    subscriber = None
    received = []

    def stop():
        if process is not None and process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=5)

    def callback(frame, view):
        # The helper logs callback exceptions, so assert outside its callback.
        received.append((frame, view.copy()))

    try:
        old_region = None
        for generation in range(2):
            with (tmp_path / f"producer-{generation}.log").open("w") as log:
                process = subprocess.Popen(
                    [os.environ["SHM_TEST_PRODUCER"], str(tmp_path)],
                    stdout=log, stderr=subprocess.STDOUT,
                )
                deadline = time.monotonic() + 10
                while not list(tmp_path.glob("*.sock")):
                    assert process.poll() is None
                    assert time.monotonic() < deadline
                    time.sleep(0.02)
                time.sleep(0.2)
                if subscriber is None:
                    subscriber = SharedMemoryFrameSubscriber(
                        node, "/test_camera/color/shm/region", "/test_camera/color/shm/frame",
                        callback,
                    )
                received.clear()
                while len([item for item in received if item[0].region_id != old_region]) < 5:
                    assert process.poll() is None
                    assert time.monotonic() < deadline
                    rclpy.spin_once(node, timeout_sec=0.05)
                current = [item for item in received if item[0].region_id != old_region]
                assert len({item[0].region_id for item in current}) == 1
                for frame, pixels in current:
                    assert frame.header.frame_id == "test_camera_color_optical_frame"
                    assert pixels.shape == (2, 3, 4)
                    assert pixels.dtype == np.uint8
                    np.testing.assert_array_equal(pixels, 17 + frame.slot_index)
                old_region = current[-1][0].region_id
                stop()
                assert not list(tmp_path.glob("*.sock"))
    finally:
        stop()
        if subscriber is not None:
            subscriber.shutdown()
        node.destroy_node()
        rclpy.shutdown()
