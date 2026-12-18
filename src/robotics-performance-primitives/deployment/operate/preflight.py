# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Read-only host checks before an operator-approved Compose cutover."""

import argparse
import os
from pathlib import Path
import re
import subprocess
import sys

from deployment.render.camera_config import load_mapping


def online_host_cpus(path: Path = Path("/sys/devices/system/cpu/online")) -> set[int]:
    """Read online CPUs, including isolated CPUs absent from the caller's affinity."""
    value = path.read_text().strip()
    if not re.fullmatch(r"\d+(?:-\d+)?(?:,\d+(?:-\d+)?)*", value):
        raise ValueError(f"Invalid online CPU list in {path}: {value!r}")
    available = set()
    for part in value.split(","):
        endpoints = [int(item) for item in part.split("-")]
        if endpoints[0] > endpoints[-1]:
            raise ValueError(f"Reversed online CPU range in {path}")
        available.update(range(endpoints[0], endpoints[-1] + 1))
    return available


# Process basenames that identify the live owner of each service.
SERVICE_OWNERS = {
    "robot-hardware": ("ros2_control_node", "franka_continuous_gripper_node"),
    "camera-capture": ("camera_capture_node", "realsense2_camera_node"),
}


def intel_vpu_loaded(modules: Path = Path("/proc/modules")) -> bool:
    """The kernel driver behind /dev/accel (Intel NPU)."""
    try:
        return any(line.split(" ", 1)[0] == "intel_vpu" for line in modules.read_text().splitlines())
    except OSError:
        return False


def check_host(compose: dict) -> list[str]:
    """Report missing artifacts/devices/images and conflicting process owners."""
    errors = []
    images = set()
    simulated = compose.get("x-rpp-hardware") == "simulated"
    for name, service in compose["services"].items():
        images.add(service["image"])
        for mount in service.get("volumes", []):
            source = Path(mount["source"])
            if not source.exists():
                errors.append(f"{name}: missing mount source {source}")
            elif not mount["read_only"] and not os.access(source, os.W_OK):
                errors.append(f"{name}: writable mount is not writable: {source}")
            if mount["target"] in {"/models/semantic", "/models/pi05"} and source.is_dir():
                if not any(source.iterdir()):
                    errors.append(f"{name}: model directory is empty: {source}")
            if mount["target"] == "/etc/rpp/config" and name == "pi05-policy":
                config = source / "pi05_deployment.yaml"
                try:
                    settings = load_mapping(config)
                    if settings.get("headless") is not True:
                        errors.append("pi05-policy: headless must be true for staged bringup")
                    model_path = Path(settings["model"])
                    model_relative = model_path.relative_to("/models/pi05")
                    model_mount = next((m for m in service.get("volumes", [])
                                        if m["target"] == "/models/pi05"), None)
                    if model_mount is None:
                        raise ValueError("missing Pi0.5 model mount")
                    model_source = Path(model_mount["source"]).resolve()
                    model = (model_source / model_relative).resolve()
                    if not model.is_relative_to(model_source) or not model.is_dir():
                        raise ValueError(f"model not found in Pi0.5 model mount: {model_path}")
                    runtime = settings["runtime_config"]
                    if not isinstance(runtime, str) or not runtime:
                        raise ValueError("runtime_config must be a nonempty path")
                    runtime_path = Path(runtime)
                    if runtime_path.is_absolute():
                        runtime_path = runtime_path.relative_to("/etc/rpp/config")
                    resolved = (source / runtime_path).resolve()
                    if not resolved.is_relative_to(source.resolve()) or not resolved.is_file():
                        raise ValueError(f"runtime_config not found in site config: {runtime}")
                except (OSError, ValueError, KeyError, TypeError) as error:
                    errors.append(f"pi05-policy: invalid deployment configuration: {error}")
            if mount["target"] == "/etc/rpp/config" and name == "robot-hardware" and not simulated:
                gripper = source / "nodes/gripper.yaml"
                try:
                    settings = load_mapping(gripper)["/**"]["ros__parameters"]
                    if settings.get("home_on_start") is not False:
                        errors.append("robot-hardware: gripper startup homing must be explicitly false")
                except (OSError, ValueError, KeyError) as error:
                    errors.append(f"robot-hardware: invalid gripper configuration: {error}")
            if mount["target"] == "/etc/rpp/config" and name == "action-executor":
                executor = source / "nodes/action-executor.yaml"
                try:
                    settings = load_mapping(executor)["action_chunk_executor"]["ros__parameters"]
                    if settings.get("prepare_on_start") is not False:
                        errors.append("action-executor: prepare_on_start must be explicitly false")
                except (OSError, ValueError, KeyError) as error:
                    errors.append(f"action-executor: invalid configuration: {error}")
        for device in service.get("devices", []):
            source = Path(device.split(":", 1)[0])
            if not source.exists():
                errors.append(f"{name}: missing device {source}")
        cpuset = service.get("cpuset")
        if cpuset:
            requested = set()
            available = online_host_cpus()
            for part in cpuset.split(","):
                endpoints = [int(value) for value in part.split("-")]
                if endpoints[0] > endpoints[-1] or endpoints[-1] > max(available):
                    errors.append(f"{name}: CPU range outside online host CPUs")
                    break
                requested.update(range(endpoints[0], endpoints[-1] + 1))
            if not requested <= available:
                errors.append(f"{name}: CPU mask includes offline or absent host CPUs")
        devices = [entry.split(":", 1)[0] for entry in service.get("devices", [])]
        if name == "camera-capture" and not any(
            device.startswith(("/dev/video", "/dev/bus/usb/")) for device in devices
        ):
            errors.append("camera-capture: map the discovered USB/video devices before cutover")
    for kind, spec in sorted((compose.get("x-rpp-accelerators") or {}).items()):
        device = Path(spec["device"])
        if not device.exists():
            if spec["required"]:
                errors.append(f"accelerator {kind}: {device} is missing on this host")
            continue
        owner = device.stat().st_gid
        if owner != spec["group"]:
            errors.append(f"accelerator {kind}: {device} belongs to group {owner}, the site declares {spec['group']}")
        if kind == "npu" and spec["required"] and not intel_vpu_loaded():
            errors.append("accelerator npu: kernel module intel_vpu is not loaded")
        for name, service in compose["services"].items():
            mounts = [entry.split(":", 1)[0] for entry in service.get("devices", [])]
            if str(device) in mounts and str(spec["group"]) not in service.get("group_add", []):
                errors.append(f"{name}: mounts {device} without its group {spec['group']}")
    for image in sorted(images):
        result = subprocess.run(
            ["docker", "image", "inspect", image], capture_output=True, text=True,
        )
        if result.returncode:
            errors.append(f"Image unavailable: {image}")
    for process in Path("/proc").iterdir():
        if not process.name.isdigit() or int(process.name) == os.getpid():
            continue
        try:
            argv = (process / "cmdline").read_bytes().split(b"\0")
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue
        for service, executables in SERVICE_OWNERS.items():
            if service not in compose["services"]:
                continue
            if any(Path(arg.decode(errors="replace")).name.removesuffix(".py") in executables
                   for arg in argv if arg):
                errors.append(f"{service}: existing process owner PID {process.name}; cutover blocked")
    return errors


def main(argv: list[str] | None = None) -> int:
    """Fail closed without stopping processes or modifying devices."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--compose", type=Path, required=True)
    args = parser.parse_args(argv)
    try:
        errors = check_host(load_mapping(args.compose))
    except (OSError, ValueError, KeyError) as error:
        print(f"Preflight failed: {error}", file=sys.stderr)
        return 2
    for error in errors:
        print(error, file=sys.stderr)
    if errors:
        return 1
    print("Host prerequisites passed. This is not motion authorization or GPU qualification.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
