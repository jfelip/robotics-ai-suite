# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Validate installed runtime binaries inside a network/device-isolated image."""

import argparse
import ctypes
from pathlib import Path
import subprocess


EXECUTABLES = {
    "calibration": ["online_camera_calibration/online_camera_calibration_node"],
    "ui": ["object_manipulation_primitives_rviz/libobject_manipulation_primitives_rviz.so"],
    "control": ["controller_manager/ros2_control_node",
                "policy_execution_guardrails/intel_peg_node",
                "franka_continuous_gripper/franka_continuous_gripper_node"],
    "capture": ["rpp_camera_capture/camera_capture_node"],
    "perception": ["tsdf_esdf_ros/tsdf_esdf_field_stream",
                   "semantic_vision_ros/vision_infer_node"],
}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--family", required=True, choices=[*EXECUTABLES, "orchestration"])
    args = parser.parse_args()
    if args.family == "orchestration":
        from object_manipulation_primitives.coordinator import ManipulationCoordinator
        from object_manipulation_primitives.mode_orchestrator import ModeOrchestrator
        from action_chunk_executor.action_chunk_executor_node import ActionChunkExecutorNode
        from ament_index_python.packages import get_package_share_directory
        import rclpy

        # The nodes have robot-neutral defaults; load the reference configs shipped with them.
        configs = [
            Path(get_package_share_directory(package)) / "config" / name
            for package, name in (("object_manipulation_primitives", "mode_orchestrator.yaml"),
                                  ("action_chunk_executor", "action_chunk_executor.yaml"),
                                  ("object_manipulation_primitives", "manipulation_coordinator.yaml"))
        ]
        rclpy.init(args=["--ros-args", *[arg for config in configs
                                         for arg in ("--params-file", str(config))]])
        nodes = []
        try:
            nodes.append(ModeOrchestrator())
            nodes.append(ActionChunkExecutorNode())
            nodes.append(ManipulationCoordinator())
            assert len({node.get_name() for node in nodes}) == 3
            print("PASS: three installed orchestration nodes initialized without hardware")
        finally:
            for node in reversed(nodes):
                if hasattr(node, "prepare_shutdown"):
                    node.prepare_shutdown()
                node.destroy_node()
            rclpy.try_shutdown()
        return
    from ament_index_python.packages import get_package_prefix

    if args.family == "capture":
        ctypes.CDLL("libze_intel_gpu.so.1")
        ctypes.CDLL("libur_adapter_level_zero.so.0")
        ctypes.CDLL("libur_adapter_level_zero_v2.so.0")
        shm_prefix = Path(get_package_prefix("rpp_camera_shm"))
        for entry in ("lib/rpp_camera_shm/shm_image_compressor",
                      "lib/rpp_camera_shm/image_resize_compressor"):
            assert (shm_prefix / entry).is_file(), f"Missing camera compressor: {entry}"
        robot_prefix = Path(get_package_prefix("panda_umi_description"))
        camera_launch = robot_prefix / "share/panda_umi_description/launch/cameras.launch.py"
        assert camera_launch.is_file(), f"Missing camera launch: {camera_launch}"

    files = []
    for target in EXECUTABLES[args.family]:
        package, executable = target.split("/")
        prefix = Path(get_package_prefix(package))
        candidates = [prefix / "lib" / package / executable,
                      prefix / "libexec" / package / executable,
                      prefix / "lib" / executable]
        files.append(next((c for c in candidates if c.exists()), candidates[0]))
    for candidate in files:
        assert candidate.is_file(), f"Missing runtime artifact: {candidate}"
        result = subprocess.run(["ldd", str(candidate)], capture_output=True, text=True)
        assert result.returncode == 0, result.stderr
        assert "not found" not in result.stdout, result.stdout
    print(f"PASS: {len(files)} installed {args.family} runtime artifacts resolve all libraries")


if __name__ == "__main__":
    main()
