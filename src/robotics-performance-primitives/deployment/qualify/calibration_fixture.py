# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Synthetic-only configuration for real AprilTag calibration and robot masking."""

import copy

from deployment.qualify.camera_fixture.patterns import CALIBRATION_CAMERAS as CAMERAS, GRID, REFERENCE


ROBOT = """<robot name="synthetic_mask">
<link name="synthetic_base"/>
<link name="moving_box"><collision><origin xyz="0 0 0.52"/>
<geometry><box size="0.12 0.12 0.12"/></geometry></collision></link>
<joint name="slide" type="prismatic"><parent link="synthetic_base"/>
<child link="moving_box"/><axis xyz="1 0 0"/>
<limit lower="-0.2" upper="0.2" effort="1" velocity="1"/></joint></robot>"""


def configure(native: dict, nodes: dict) -> dict:
    """Use real detector policy structure with known synthetic camera/tag geometry."""
    calibration = copy.deepcopy(native)
    calibration["base_frame_id"] = REFERENCE
    calibration["fusion_policy"].update(minimum_inliers=5, window_capacity=30, window_duration_s=3.0)
    calibration["stability_policy"]["minimum_valid_samples"] = 8
    calibration["input_policy"]["dead_stream_timeout_s"] = 1.0
    calibration["persistence"]["enabled"] = False
    calibration["overlay"]["enabled"] = False
    calibration["apriltag_policy"]["family"] = "tag36h11"
    calibration["cameras"] = [{
        "name": name, "serial_number": f"synthetic-{index}",
        "enabled": True, "color_topic": f"/{name}/color/image_raw",
        "color_info_topic": f"/{name}/color/camera_info",
        "optical_frame": f"{name}_color_optical_frame", "link_frame": f"{name}_link",
        "expected_encoding": "bgr8",
    } for index, name in enumerate(CAMERAS)]
    calibration["tags"] = [{
        "id": tag, "size_m": 0.16,
        "pose_in_base": {"translation_m": [0.0, 0.0, 1.0],
                         "quaternion_xyzw": [0.0, 0.0, 0.0, 1.0]},
    } for tag in (0, 10, 11)]
    nodes["tsdf_esdf_snapshot_provider"]["ros__parameters"].update(
        camera_ids=list(CAMERAS), minimum_observation_count=3,
    )
    nodes["tsdf_esdf_field_stream"]["ros__parameters"].update(
        require_robot_mask=True, confirmed_multiview=True, robot_mask_topic="/robot_geometry/mask",
        max_robot_mask_age_ms=500.0, max_robot_mask_capture_skew_ms=300.0,
    )
    nodes["robot_geometry_mask"] = {"ros__parameters": {
        "robot_description": ROBOT, "robot_root_link": REFERENCE,
        "joint_state_topic": "/fixture/joints", "output_topic": "/robot_geometry/mask",
        "max_publish_rate_hz": 15.0, "joint_state_timeout_sec": 0.5,
        "grid.frame_id": REFERENCE, "grid.size_x": GRID[0], "grid.size_y": GRID[1],
        "grid.size_z": GRID[2], "grid.origin_x": -0.3, "grid.origin_y": -0.25,
        "grid.origin_z": 0.2, "grid.voxel_size": 0.025,
        "mask.padding": 0.0, "mask.local_voxel_size": 0.01,
    }}
    return calibration
