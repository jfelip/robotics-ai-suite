# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Assert actual detector acceptance, live masking and stale-mask fail-closed behavior."""

import argparse
import json
from pathlib import Path
import time

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from robot_geometry_mask_msgs.msg import DenseRobotMask
from tf2_msgs.msg import TFMessage
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data

from patterns import CALIBRATION_CAMERAS as CAMERAS, GRID, REFERENCE, usable_esdf_samples
from probe import Probe, stamp


class CalibrationProbe(Probe):
    def __init__(self):
        super().__init__()
        self.accepted = {}
        self.statuses = {}
        self.mask = None
        self.create_subscription(TFMessage, "/tf_static", self.tf,
                                 QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(DiagnosticArray, "/online_camera_calibration/status", self.status, 10)
        self.create_subscription(DenseRobotMask, "/robot_geometry/mask", self.on_mask, qos_profile_sensor_data)

    def tf(self, message):
        for transform in message.transforms:
            if transform.header.frame_id == REFERENCE:
                self.accepted[transform.child_frame_id] = transform

    def status(self, message):
        for status in message.status:
            self.statuses[status.name] = status.message

    def on_mask(self, message):
        self.mask = message
        self.counts["mask"] += 1

    def until(self, condition, label, timeout=30):
        deadline = time.monotonic() + timeout
        while not condition():
            if time.monotonic() >= deadline:
                raise AssertionError(f"{label}: statuses={self.statuses} counts={dict(self.counts)}")
            rclpy.spin_once(self, timeout_sec=0.05)

    def fields(self):
        return self.mask is not None and self.tsdf and self.esdf and self.manifests

    def accepted_and_masked(self, shift=0.0):
        self.until(lambda: all(f"{camera}_link" in self.accepted for camera in CAMERAS)
                   and self.fields(), "calibration/mask/field readiness")
        self.until(lambda: all(self.statuses.get(f"online_camera_calibration/{camera}") == "ACCEPTED"
                               for camera in CAMERAS), "AprilTag acceptance")
        poses = {}
        for index, camera in enumerate(CAMERAS):
            transform = self.accepted[f"{camera}_link"]
            xyz = transform.transform.translation
            poses[camera] = [xyz.x, xyz.y, xyz.z]
            # Known 0.16 m tag, 128 px edge, 800 px focal length: 1 m range.
            assert abs(xyz.x - (index * 0.02 + shift)) < 0.025, poses
            assert abs(xyz.y) < 0.025 and abs(xyz.z) < 0.04, poses
        self.until(lambda: self.esdf[-1].mask_applied and self.tsdf[-1].mask_applied, "mask applied")
        mask = self.mask
        assert (mask.size_x, mask.size_y, mask.size_z) == GRID
        assert mask.header.frame_id == REFERENCE and mask.encoding == 1
        bits = np.unpackbits(np.frombuffer(mask.data, np.uint8), bitorder="little")[:int(np.prod(GRID))]
        assert 10 < bits.sum() < bits.size // 2
        products = self.tsdf[-1], self.esdf[-1]
        for product in products:
            assert product.provenance.mask_applied
            assert product.provenance.mask_sequence > 0
            assert stamp(product.provenance.joint_state_stamp) > 0
        # Verify the actual field flags contain robot exclusion, not merely a bool.
        assert (np.asarray(products[0].flags) & 32).sum() > 0
        assert ((np.asarray(products[1].flags) & 32) != 0).sum() > 0
        self.until(lambda: usable_esdf_samples(self.esdf[-1].distances_m, self.esdf[-1].flags).sum() > 10,
                   "usable masked ESDF")
        return {"accepted_camera_poses": poses, "mask_voxels": int(bits.sum()),
                "mask_applied": True, "joint_sequence": products[1].provenance.mask_sequence}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--phase", required=True)
    parser.add_argument("--mode", choices=["baseline", "faults"], default="baseline")
    parser.add_argument("--shift", type=float, default=0.0)
    args = parser.parse_args()
    rclpy.init()
    node = CalibrationProbe()
    try:
        result = {"baseline": node.accepted_and_masked(shift=args.shift)}
        if args.mode == "faults":
            initial = bytes(node.mask.data)
            node.call("shifted", True)
            node.until(lambda: bytes(node.mask.data) != initial, "mask follows joint motion")
            result["mask_follows_joints"] = True
            node.call("joints", False)
            result["stale_mask_stops_field"] = node.quiet(["mask", "tsdf", "esdf"])
            assert node.manifests, "No ongoing camera snapshots"
            before = node.counts["manifest"]
            node.spin_for(0.5)
            assert node.counts["manifest"] > before
            node.call("joints", True)
            before = node.counts["esdf"]
            node.until(lambda: node.counts["esdf"] > before + 2, "mask recovery")
            node.call("tags", False)
            before_tf = dict(node.accepted)
            node.spin_for(2.0)
            # Loss of tags must not invent a new accepted camera transform.
            assert node.accepted == before_tf
            node.call("tags", True)
            result["recovery"] = node.accepted_and_masked()
            old_stamp = max(stamp(value.header.stamp) for value in node.accepted.values())
            node.call("camera_moved", True)
            node.until(lambda: all(
                abs(node.accepted[f"{camera}_link"].transform.translation.x - (i * 0.02 - 0.04)) < 0.015
                for i, camera in enumerate(CAMERAS)), "new calibration acceptance", timeout=40)
            node.until(lambda: len(node.manifests[-1].observations) == 3 and all(
                abs(obs.depth_to_reference_transform.transform.translation.x - (i * 0.02 - 0.04)) < 0.015
                for i, obs in enumerate(node.manifests[-1].observations)), "updated snapshot TF")

            def new_geometry():
                snapshots = {stamp(manifest.provenance.capture_stamp) for manifest in node.manifests
                             if len(manifest.observations) == 3 and all(
                                 abs(obs.depth_to_reference_transform.transform.translation.x
                                     - (i * 0.02 - 0.04)) < 0.015
                                 for i, obs in enumerate(manifest.observations))}
                return (stamp(node.esdf[-1].provenance.capture_stamp) in snapshots
                        and stamp(node.esdf[-1].provenance.capture_stamp) > old_stamp)
            node.until(new_geometry, "field tied to newly accepted calibration snapshots")
            result["camera_recalibration"] = node.accepted_and_masked(shift=-0.04)
            result["field_matches_new_calibration_capture"] = True
        Path(f"/results/{args.phase}.json").write_text(json.dumps({
            "passed": True, "phase": args.phase, "details": result,
        }, indent=2) + "\n")
        print(f"PASS: {args.phase}", flush=True)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
