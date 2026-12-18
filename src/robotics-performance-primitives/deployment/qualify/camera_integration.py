# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Run synthetic camera/SCM_RIGHTS/TSDF integration in an isolated Compose project."""

import argparse
import copy
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import uuid

import yaml

from deployment.qualify.camera_fixture.patterns import CAMERAS, GRID, HEIGHT, OUTPUT_HEIGHT, OUTPUT_WIDTH
from deployment.qualify.camera_fixture.patterns import PADDING, REFERENCE, SLOTS, WIDTH
from deployment.qualify.camera_fixture.patterns import CALIBRATION_CAMERAS
from deployment.qualify.calibration_fixture import configure


def configuration() -> dict:
    """Define explicit synthetic-only camera/geometry settings."""
    return {
        "shm_image_compressor": {"ros__parameters": {
            "camera_names": list(CAMERAS),
            "region_topics": [f"/{camera}/color/shm/region" for camera in CAMERAS],
            "frame_topics": [f"/{camera}/color/shm/frame" for camera in CAMERAS],
            "output_topics": [f"/{camera}/color/image_raw_c/compressed" for camera in CAMERAS],
            "output_width": OUTPUT_WIDTH, "output_height": OUTPUT_HEIGHT, "png_compression": 3,
        }},
        "tsdf_esdf_snapshot_provider": {"ros__parameters": {
            "camera_ids": list(CAMERAS),
            "depth_shm_region_topic_pattern": "/{camera_id}/aligned_depth_to_color/shm/region",
            "depth_shm_frame_topic_pattern": "/{camera_id}/aligned_depth_to_color/shm/frame",
            "camera_info_topic_pattern": "/{camera_id}/color/camera_info",
            "camera_qos_reliable": False, "update_mode": "cohort",
            "minimum_observation_count": 2, "depth_images_are_rectified": True,
            "reference_frame_id": REFERENCE, "max_skew_ms": 100.0,
            "max_image_age_ms": 500.0, "max_tf_age_ms": 500.0,
            "queue_capacity": 4, "manifest_topic": "/snapshot/manifest",
            "provider_instance": "synthetic_rig", "provider_instance_id": 99,
            "provider_epoch": 1, "calibration_generation": 1,
        }},
        "tsdf_esdf_field_stream": {"ros__parameters": {
            "grid_nx": GRID[0], "grid_ny": GRID[1], "grid_nz": GRID[2],
            "voxel_size_m": 0.025, "origin_x_m": -0.3, "origin_y_m": -0.25,
            "origin_z_m": 0.2, "grid_frame_id": REFERENCE,
            "tsdf_truncation_distance_m": 0.075, "depth_scale_m": 0.001,
            "confirmed_multiview": False, "require_robot_mask": False,
            "max_update_rate_hz": 10.0, "manifest_topic": "/snapshot/manifest",
            "tsdf_topic": "/field/tsdf", "esdf_topic": "/field/esdf",
            "field_instance_id": "synthetic_field",
        }},
    }


def compose_document(root: Path, project: str, capture: str, perception: str) -> dict:
    """Use separate IPC/PID namespaces and an internal network, never host devices."""
    fixture = Path(__file__).resolve().parent / "camera_fixture"

    def mount(source, target, readonly=True):
        return {"type": "bind", "source": str(source), "target": target,
                "read_only": readonly, "bind": {"create_host_path": False}}

    common = {
        "user": f"{os.getuid()}:{os.getgid()}", "init": True,
        "read_only": True, "cap_drop": ["ALL"], "security_opt": ["no-new-privileges:true"],
        "mem_limit": "1g", "cpus": 1.0, "pids_limit": 128,
        "restart": "no", "stop_signal": "SIGINT", "stop_grace_period": "5s",
        "tmpfs": ["/tmp:rw,nosuid,nodev,size=128m"],
        "environment": {
            "ROS_DOMAIN_ID": "218", "RMW_IMPLEMENTATION": "rmw_cyclonedds_cpp",
            "CYCLONEDDS_URI": "file:///test-config/dds.xml",
            "ROS_HOME": "/tmp/ros", "ROS_LOG_DIR": "/tmp/ros",
            "PYTHONDONTWRITEBYTECODE": "1", "PYTHONUNBUFFERED": "1",
        },
        "entrypoint": ["/bin/bash", "-c",
                       'source /opt/ros/jazzy/setup.bash && source /opt/rpp/setup.bash && exec "$@"',
                       "camera-integration"],
        "volumes": [
            mount(fixture, "/fixture"), mount(root / "config", "/test-config"),
            mount(root / "sockets", "/run/rpp/camera_shm", False),
            mount(root / "state", "/state", False),
            mount(root / "results", "/results", False),
        ],
        "logging": {"driver": "json-file", "options": {"max-size": "5m", "max-file": "2"}},
    }
    specifications = {
        "producer": (capture, ["python3", "/fixture/producer.py"]),
        "compressor": (capture, ["ros2", "run", "rpp_camera_shm", "shm_image_compressor"]),
        "snapshot": (perception, ["ros2", "run", "tsdf_esdf_ros", "tsdf_esdf_snapshot_provider"]),
        "field": (perception, ["ros2", "run", "tsdf_esdf_ros", "tsdf_esdf_field_stream"]),
        "probe": (perception, ["python3", "/fixture/probe.py"]),
    }
    services = {}
    for name, (image, command) in specifications.items():
        services[name] = copy.deepcopy(common)
        services[name].update(image=image, command=command)
        if name in {"compressor", "snapshot", "field"}:
            command += ["--ros-args", "--params-file", "/test-config/nodes.yaml"]
    return {"name": project, "services": services, "networks": {"default": {"internal": True}}}


def run(output: Path, capture: str, perception: str, calibration: str | None = None) -> None:
    """Run late-join, in-place mutation, restart and staleness checks with cleanup."""
    if os.getuid() == 0:
        raise ValueError("Run this test as a non-root host user")
    output.mkdir(exist_ok=False, parents=False)
    images = {}
    for image in (capture, perception, *([calibration] if calibration else [])):
        details = json.loads(subprocess.run(
            ["docker", "image", "inspect", image], check=True, capture_output=True, text=True,
        ).stdout)[0]
        images[image] = {"id": details["Id"], "labels": details["Config"].get("Labels", {})}
    report = {
        "passed": False, "images": images, "phases": [], "gpu_qualification": "skipped",
        "fixture": {
            "cameras": list(CALIBRATION_CAMERAS if calibration else CAMERAS), "input_shape": [HEIGHT, WIDTH],
            "policy_output_shape": [OUTPUT_HEIGHT, OUTPUT_WIDTH, 3],
            "row_padding_bytes": PADDING, "ring_slots": SLOTS, "input_rate_hz": 10,
            "depth_units": "millimetres", "grid_dimensions": list(GRID),
            "max_image_age_ms": 500, "robot_mask_required": bool(calibration),
            "synthetic_camera_tf": not bool(calibration), "neural_inference_tested": False,
            "real_apriltag_calibration": bool(calibration),
            "devices_exposed": [], "ros_domain_id": 218,
        },
    }
    with tempfile.TemporaryDirectory(prefix="rpp-camera-test-") as directory:
        root = Path(directory)
        for name in ("config", "sockets", "state", "results"):
            (root / name).mkdir(mode=0o700)
        peers = "".join(f'<Peer Address="{name}"/>' for name in
                        ("producer", "compressor", "snapshot", "field", "probe",
                         * (("calibration", "mask") if calibration else ())))
        (root / "config/dds.xml").write_text(
            '<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="eth0"/>'
            '</Interfaces><AllowMulticast>false</AllowMulticast></General><Discovery>'
            '<ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>64</MaxAutoParticipantIndex>'
            f'<Peers>{peers}</Peers></Discovery></Domain></CycloneDDS>'
        )
        nodes = configuration()
        compose = compose_document(root, "rpp-camera-" + uuid.uuid4().hex[:10], capture, perception)
        if calibration:
            native = yaml.safe_load(subprocess.run([
                "docker", "run", "--rm", "--network", "none", "--read-only",
                "--cap-drop", "ALL", "--entrypoint", "cat", calibration,
                "/opt/rpp/share/online_camera_calibration/config/online_camera_calibration.yaml",
            ], check=True, capture_output=True, text=True, timeout=30).stdout)
            (root / "config/calibration.yaml").write_text(yaml.safe_dump(configure(native, nodes)))
            compose["services"]["producer"]["command"] = ["python3", "/fixture/calibrated_producer.py"]
            for name, image, command_args in [
                ("calibration", calibration, [
                    "ros2", "launch", "online_camera_calibration", "online_camera_calibration.launch.py",
                    "config:=/test-config/calibration.yaml",
                ]),
                ("mask", perception, [
                    "ros2", "run", "rpp_robot_geometry_mask", "robot_geometry_mask_node",
                    "--ros-args", "--params-file", "/test-config/nodes.yaml",
                ]),
            ]:
                compose["services"][name] = copy.deepcopy(compose["services"]["field"])
                compose["services"][name].update(image=image, command=command_args)
        (root / "config/nodes.yaml").write_text(yaml.safe_dump(nodes))
        path = root / "compose.yaml"
        path.write_text(yaml.safe_dump(compose))
        base = ["docker", "compose", "-f", str(path)]

        def command(arguments, timeout=60):
            completed = subprocess.run(
                [*base, *arguments], capture_output=True, text=True, timeout=timeout,
            )
            with (output / "commands.log").open("a") as log:
                log.write(f"\nCOMMAND: {arguments!r}\n{completed.stdout}\n{completed.stderr}")
            if completed.returncode:
                raise RuntimeError(
                    f"Compose command failed ({completed.returncode}): {arguments}\n"
                    + (completed.stdout + completed.stderr)[-3000:]
                )
            return completed

        def probe(phase, *arguments):
            script = "calibration_probe.py" if calibration else "probe.py"
            command(["run", "--rm", "--no-deps", "probe", "python3", "/fixture/" + script,
                     "--phase", phase, *arguments], timeout=100 if calibration else 65)
            result = json.loads((root / "results" / f"{phase}.json").read_text())
            assert result["passed"], result
            report["phases"].append(result)
            print(f"PASS: {phase}", flush=True)
            return result

        try:
            command(["config", "--quiet"])
            if calibration:
                command(["up", "-d", "--no-build", "producer", "calibration", "mask", "snapshot", "field"])
                probe("apriltag-and-mask")
                probe("mask-motion-and-faults", "--mode", "faults")
                command(["restart", "calibration", "mask", "snapshot", "field"])
                probe("calibration-mask-restart", "--shift", "-0.04")
            else:
                command(["up", "-d", "--no-build", "producer"])
                probe("producer-ready", "--mode", "ready")
                command(["up", "-d", "--no-build", "compressor", "snapshot", "field"])
                baseline = probe("late-join", "--revision", "10")
                probe("in-place-memfd-update", "--mode", "mutate", "--revision", "11")
                probe("updated-camera-transform", "--mode", "shift", "--revision", "11", "--tf-shift", "0.05")
                command(["restart", "compressor", "snapshot", "field"])
                probe("consumer-restart", "--revision", "11", "--tf-shift", "0.05")
                command(["kill", "-s", "SIGKILL", "producer"])
                probe("producer-loss", "--mode", "silence")
                command(["start", "producer"])
                restarted = probe("producer-restart-new-memfd", "--revision", "20")
                assert restarted["details"]["memfd_inodes"] != baseline["details"]["memfd_inodes"], (
                    "Restart did not create new memfd regions"
                )
                probe("invalid-and-stale-inputs", "--mode", "faults", "--revision", "20")
            report["passed"] = True
        except Exception as error:
            report["error"] = str(error)
            raise
        finally:
            try:
                logs = subprocess.run(
                    [*base, "logs", "--no-color", "--tail", "300"],
                    capture_output=True, text=True, timeout=15,
                )
                (output / "containers.log").write_text(logs.stdout + logs.stderr)
                if logs.returncode:
                    raise RuntimeError(f"Container log collection failed: {logs.stderr}")
            except (OSError, RuntimeError, subprocess.SubprocessError) as error:
                report["log_error"] = str(error)
                report["passed"] = False
                print(f"Log collection failed: {error}", file=sys.stderr)
            finally:
                try:
                    cleanup = subprocess.run(
                        [*base, "down", "--timeout", "5"], capture_output=True, text=True, timeout=35,
                    )
                    report["cleanup_succeeded"] = cleanup.returncode == 0
                    (output / "cleanup.log").write_text(cleanup.stdout + cleanup.stderr)
                    if cleanup.returncode:
                        raise RuntimeError(f"Test cleanup failed: {cleanup.stderr}")
                except (OSError, RuntimeError, subprocess.SubprocessError) as error:
                    report.update(passed=False, cleanup_succeeded=False, cleanup_error=str(error))
                    raise
                finally:
                    (output / "report.json").write_text(json.dumps(report, indent=2) + "\n")
            if report.get("log_error"):
                raise RuntimeError(report["log_error"])


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True, help="New directory for evidence and logs")
    parser.add_argument("--capture-image", default="rpp-capture:0.1.0")
    parser.add_argument("--perception-image", default="rpp-perception:0.1.0")
    parser.add_argument("--with-calibration-mask", action="store_true")
    parser.add_argument("--calibration-image", default="rpp-calibration:0.1.0")
    args = parser.parse_args(argv)
    try:
        run(args.output.resolve(), args.capture_image, args.perception_image,
            args.calibration_image if args.with_calibration_mask else None)
        print("PASS: synthetic camera/SHM/geometry integration; no hardware or GPU access")
        return 0
    except (OSError, ValueError, RuntimeError, AssertionError, subprocess.SubprocessError) as error:
        print(f"Camera integration failed: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
