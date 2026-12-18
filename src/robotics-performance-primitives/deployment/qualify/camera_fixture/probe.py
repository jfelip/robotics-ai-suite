# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Verify real container consumers against deterministic camera contracts."""

import argparse
from collections import defaultdict, deque
import json
import os
from pathlib import Path
import time

import cv2
import numpy as np
import rclpy
from rpp_camera_msgs.msg import SharedMemoryFrame, SharedMemoryRegion
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from std_srvs.srv import SetBool, Trigger
from tsdf_esdf_msgs.msg import EsdfProduct, SnapshotManifest, TsdfProduct

from patterns import CAMERAS, FOCAL, GRID, HEIGHT, OUTPUT_HEIGHT, OUTPUT_WIDTH, REFERENCE
from patterns import SLOTS, WIDTH, depth_mm, resized_bgr, usable_esdf_samples


def stamp(value):
    return value.sec * 1_000_000_000 + value.nanosec


class Probe(Node):
    def __init__(self):
        super().__init__("synthetic_camera_probe")
        self.frames = {}
        self.regions = {}
        self.images = {camera: deque(maxlen=30) for camera in CAMERAS}
        self.manifests = deque(maxlen=30)
        self.tsdf = deque(maxlen=30)
        self.esdf = deque(maxlen=30)
        self.counts = defaultdict(int)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for camera in CAMERAS:
            self.create_subscription(
                CompressedImage, f"/{camera}/color/image_raw_c/compressed",
                lambda message, c=camera: self.record(self.images[c], f"rgb:{c}", message), 10,
            )
            for depth, suffix in ((False, "color"), (True, "aligned_depth_to_color")):
                self.create_subscription(
                    SharedMemoryFrame, f"/{camera}/{suffix}/shm/frame",
                    lambda message, c=camera, d=depth: self.frame(c, d, message),
                    qos_profile_sensor_data,
                )
                self.create_subscription(
                    SharedMemoryRegion, f"/{camera}/{suffix}/shm/region",
                    lambda message, c=camera, d=depth: self.regions.update({(c, d): message}),
                    latched,
                )
        self.create_subscription(
            SnapshotManifest, "/snapshot/manifest",
            lambda m: self.record(self.manifests, "manifest", m), 10,
        )
        self.create_subscription(
            TsdfProduct, "/field/tsdf", lambda m: self.record(self.tsdf, "tsdf", m), 10,
        )
        self.create_subscription(
            EsdfProduct, "/field/esdf", lambda m: self.record(self.esdf, "esdf", m), 10,
        )

    def record(self, queue, key, message):
        queue.append(message)
        self.counts[key] += 1

    def frame(self, camera, depth, message):
        self.frames[(camera, depth, stamp(message.header.stamp))] = message
        if len(self.frames) > 1000:
            del self.frames[next(iter(self.frames))]

    def spin_for(self, duration):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)

    def call(self, name, value=None):
        service = Trigger if value is None else SetBool
        client = self.create_client(service, "/fixture/" + name)
        try:
            assert client.wait_for_service(timeout_sec=10), f"Missing fixture service: {name}"
            request = service.Request() if value is None else service.Request(data=value)
            future = client.call_async(request)
            rclpy.spin_until_future_complete(self, future, timeout_sec=5)
            assert future.done(), f"Fixture request timed out: {name}"
            response = future.result()
            assert response.success, response.message
            return response.message
        finally:
            self.destroy_client(client)

    def validate(self, revision, tf_shift=0.0, timeout=25.0):
        verified = {camera: set() for camera in CAMERAS}
        manifest_stamps = set()
        field_sequences = set()
        start = time.monotonic()
        minimum_stamp = self.get_clock().now().nanoseconds
        while time.monotonic() - start < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
            for index, camera in enumerate(CAMERAS):
                for message in self.images[camera]:
                    key = stamp(message.header.stamp)
                    if key < minimum_stamp:
                        continue
                    if key in verified[camera]:
                        continue
                    frame = self.frames.get((camera, False, key))
                    if frame is None or frame.frame_seq // 10000 != revision:
                        continue
                    assert message.header.frame_id == f"{camera}_color_optical_frame"
                    assert message.format == "png"
                    image = cv2.imdecode(np.frombuffer(message.data, np.uint8), cv2.IMREAD_COLOR)
                    assert image is not None and image.shape == (OUTPUT_HEIGHT, OUTPUT_WIDTH, 3)
                    np.testing.assert_array_equal(
                        image, resized_bgr(index, revision, frame.slot_index),
                        err_msg=f"Color/stride/resize mismatch for {camera}, revision {revision}",
                    )
                    assert 0 <= self.get_clock().now().nanoseconds - key < 2_000_000_000
                    verified[camera].add(key)
            for manifest in self.manifests:
                if stamp(manifest.provenance.capture_stamp) < minimum_stamp:
                    continue
                if not self.validate_manifest(manifest, revision, tf_shift):
                    continue
                manifest_stamps.add(stamp(manifest.provenance.capture_stamp))
                for tsdf in self.tsdf:
                    if stamp(tsdf.provenance.capture_stamp) not in manifest_stamps:
                        continue
                    for esdf in self.esdf:
                        if (esdf.source_tsdf_sequence != tsdf.product_sequence
                                or stamp(esdf.provenance.capture_stamp)
                                != stamp(tsdf.provenance.capture_stamp)):
                            continue
                        if self.validate_fields(tsdf, esdf):
                            field_sequences.add(tsdf.product_sequence)
            if (all(len(values) >= 3 for values in verified.values())
                    and len(manifest_stamps) >= 3 and len(field_sequences) >= 2):
                assert len(self.regions) == 4, "Late subscribers did not receive all region descriptors"
                for descriptor in self.regions.values():
                    assert descriptor.socket_path.startswith("/run/rpp/camera_shm/")
                    assert descriptor.n_slots == SLOTS
                status = json.loads(self.call("status"))
                assert all(count > 0 for count in status["transfers"].values()), status
                assert status["ipc_namespace"] != os.readlink("/proc/self/ns/ipc")
                assert status["pid_namespace"] != os.readlink("/proc/self/ns/pid")
                assert status["uid"] == os.getuid() != 0
                assert all(mode == "0o600" for mode in status["socket_modes"])
                return {
                    "revision": revision, "tf_shift_m": tf_shift,
                    "rgb_verified": {key: len(values) for key, values in verified.items()},
                    "manifests_verified": len(manifest_stamps),
                    "field_products_verified": len(field_sequences),
                    "fd_transfers": status["transfers"],
                    "separate_ipc_and_pid_namespaces": True,
                    "non_root_uid": os.getuid(),
                    "memfd_inodes": status["memfd_inodes"],
                }
        rgb_counts = {camera: len(values) for camera, values in verified.items()}
        raise AssertionError(
            f"Pipeline deadline: rgb={rgb_counts}, "
            f"manifests={len(manifest_stamps)}, fields={len(field_sequences)}, "
            f"received={dict(self.counts)}"
        )

    def validate_manifest(self, message, revision, tf_shift):
        if len(message.observations) != len(CAMERAS):
            return False
        for camera, observation in zip(CAMERAS, message.observations, strict=True):
            frame = self.frames.get((camera, True, stamp(observation.depth.source_stamp)))
            if frame is None or frame.frame_seq // 10000 != revision:
                return False
        # TF updates are asynchronous: ignore old complete snapshots until the new revision arrives.
        if any(abs(obs.depth_to_reference_transform.transform.translation.x - (i * 0.02 + tf_shift)) > 1e-6
               for i, obs in enumerate(message.observations)):
            return False
        assert message.schema_version == 1
        assert message.provenance.calibration_generation == 1
        for index, (camera, observation, calibration) in enumerate(
            zip(CAMERAS, message.observations, message.calibrations, strict=True)
        ):
            assert observation.camera_id == calibration.camera_id == camera
            depth = observation.depth
            frame = self.frames[(camera, True, stamp(depth.source_stamp))]
            assert depth.encoding == "16UC1" and not depth.is_bigendian
            assert (depth.width, depth.height, depth.step) == (WIDTH, HEIGHT, WIDTH * 2)
            assert len(depth.data) == WIDTH * HEIGHT * 2
            np.testing.assert_array_equal(
                np.frombuffer(depth.data, dtype="<u2").reshape(HEIGHT, WIDTH),
                depth_mm(index, revision, frame.slot_index),
                err_msg=f"Depth stride/units mismatch for {camera}",
            )
            assert depth.source_frame_id == f"{camera}_color_optical_frame"
            assert calibration.intrinsic_matrix[0] == calibration.intrinsic_matrix[4] == FOCAL
            assert observation.depth_to_reference_transform.header.frame_id == REFERENCE
            assert observation.depth_to_reference_transform.child_frame_id == depth.source_frame_id
            assert stamp(depth.source_stamp) == stamp(frame.header.stamp) == stamp(frame.hw_stamp)
        return True

    @staticmethod
    def validate_fields(tsdf, esdf):
        assert tsdf.schema_version == esdf.schema_version == 1
        count = int(np.prod(GRID))
        for product in (tsdf, esdf):
            assert (product.grid.nx, product.grid.ny, product.grid.nz) == GRID
            assert product.grid.frame_id == REFERENCE
            assert not product.mask_applied, "This synthetic fixture intentionally has no robot mask"
        assert len(tsdf.weights) == len(tsdf.tsdf_values) == len(tsdf.flags) == count
        assert len(esdf.distances_m) == len(esdf.flags) == count
        observed = np.asarray(tsdf.weights) > 0
        assert observed.sum() > 10, "No meaningful depth integration"
        assert np.isfinite(np.asarray(tsdf.tsdf_values)[observed]).all()
        available = usable_esdf_samples(esdf.distances_m, esdf.flags)
        assert esdf.esdf_in_meters and tsdf.tsdf_normalized
        # Early frames can have no obstacle seeds yet; require populated usable
        # products before the phase deadline instead of rejecting valid warmup.
        return available.sum() > 10

    def quiet(self, keys, duration=1.0):
        self.spin_for(1.5)
        before = dict(self.counts)
        self.spin_for(duration)
        assert all(self.counts[key] == before.get(key, 0) for key in keys), (
            f"Unexpected output after input inhibition: before={before} after={dict(self.counts)}"
        )
        return {"quiet_seconds": duration, "topics": keys}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--phase", required=True)
    parser.add_argument("--revision", type=int, default=10)
    parser.add_argument("--tf-shift", type=float, default=0.0)
    parser.add_argument("--mode", choices=["validate", "mutate", "shift", "faults", "silence", "ready"],
                        default="validate")
    args = parser.parse_args()
    rclpy.init()
    node = Probe()
    try:
        if args.mode == "ready":
            result = json.loads(node.call("status"))
        elif args.mode == "silence":
            result = node.quiet(["manifest", "tsdf", "esdf", *[f"rgb:{c}" for c in CAMERAS]])
        elif args.mode == "faults":
            result = {"baseline": node.validate(args.revision)}
            node.call("invalid", True)
            result["invalid_slots"] = node.quiet(
                ["manifest", "tsdf", "esdf", *[f"rgb:{c}" for c in CAMERAS]],
            )
            node.call("invalid", False)
            node.call("wrong_region", True)
            result["wrong_region_id"] = node.quiet(
                ["manifest", "tsdf", "esdf", *[f"rgb:{c}" for c in CAMERAS]],
            )
            node.call("wrong_region", False)
            node.call("stale", True)
            result["stale_depth"] = node.quiet(["manifest", "tsdf", "esdf"])
            assert all(node.images[c] for c in CAMERAS), "No stale color frames reached transport"
            assert all(
                node.get_clock().now().nanoseconds - stamp(node.images[c][-1].header.stamp)
                > 2_000_000_000 for c in CAMERAS
            ), "Transport did not preserve stale source timestamps"
            node.call("stale", False)
            result["recovered"] = node.validate(args.revision)
        else:
            if args.mode == "mutate":
                original = node.validate(args.revision - 1)
                node.call("mutate")
            elif args.mode == "shift":
                node.call("shift_tf")
            result = node.validate(args.revision, args.tf_shift)
            if args.mode == "mutate":
                assert result["memfd_inodes"] == original["memfd_inodes"]
                result["in_place_update_without_replacing_memfd"] = True
        Path(f"/results/{args.phase}.json").write_text(json.dumps(
            {"phase": args.phase, "passed": True, "details": result}, indent=2,
        ) + "\n")
        print(f"PASS: {args.phase}", flush=True)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
