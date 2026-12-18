# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Bounded model-only GPU tests; requires an explicitly confirmed no-motion window."""

import argparse
import json
from pathlib import Path
import platform
import shutil
import stat
import subprocess
import sys
import time

import numpy as np

from deployment.qualify.gpu_checks import compare_detections
from deployment.release.verify_bundle import sha256


def remove_test_cache(cache: Path) -> int:
    """Remove only the dedicated cache created for this test, retaining its size."""
    if cache.name != "cache" or cache.is_symlink():
        raise ValueError("Expected the dedicated non-symlink test cache directory")
    size = sum(path.stat().st_size for path in cache.rglob("*") if path.is_file())
    shutil.rmtree(cache)
    return size


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--no-motion-window-confirmed", action="store_true", required=True)
    parser.add_argument("--render-device", type=Path, default=Path("/dev/dri/renderD128"))
    parser.add_argument("--observation-dir", type=Path, required=True)
    parser.add_argument("--semantic-models", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args(argv)
    device = args.render_device.resolve()
    if device.parent != Path("/dev/dri") or not device.name.startswith("renderD"):
        raise ValueError("Only a /dev/dri/renderD* device may be exposed")
    metadata = device.stat()
    if not stat.S_ISCHR(metadata.st_mode):
        raise ValueError("Render path must be a character device")
    output = args.output.resolve()
    output.mkdir(exist_ok=False)
    cache = output / "cache"
    cache.mkdir()
    script_dir = Path(__file__).resolve().parent / "probes"
    report = {"passed": False, "scope": "bounded-model-only-gpu-tests", "production_qualified": False,
              "no_motion_window_confirmed": True, "render_device": str(device),
              "render_gid": metadata.st_gid, "host_kernel": platform.release(),
              "network": "none", "hardware_commands": 0, "checks": {}}
    try:
        report["images"] = {}
        for image in ("rpp-perception:0.1.0",):
            info = json.loads(subprocess.run(
                ["docker", "image", "inspect", image], capture_output=True, text=True, check=True,
            ).stdout)[0]
            report["images"][image] = {"id": info["Id"], "labels": info["Config"].get("Labels", {})}
        report["model_artifacts"] = {}
        semantic = args.semantic_models / "yolo26x-seg-fp16-b1-1280x1280"
        report["model_artifacts"]["semantic"] = {
            str(path.relative_to(semantic)): sha256(path)
            for path in sorted(semantic.rglob("*")) if path.is_file()
        }
        gpu_path = Path("/sys/class/drm") / device.name / "device"
        report["host_gpu"] = {
            "pci_address": gpu_path.resolve().name, "kernel_driver": (gpu_path / "driver").resolve().name,
            "vendor": (gpu_path / "vendor").read_text().strip(),
            "device": (gpu_path / "device").read_text().strip(),
        }

        def execute(label, image, command, gpu=True, timeout=300):
            container = [
                "docker", "run", "--rm", "--network", "none", "--read-only",
                "--cap-drop", "ALL", "--security-opt", "no-new-privileges",
                "--cpuset-cpus", "4,5", "--memory", "20g", "--pids-limit", "256",
                "--tmpfs", "/tmp:rw,nosuid,nodev,size=1g",
                "--mount", f"type=bind,src={output},dst=/results",
                "--mount", f"type=bind,src={script_dir},dst=/tests,readonly",
                "--mount", f"type=bind,src={args.observation_dir.resolve()},dst=/replay,readonly",
                "--mount", f"type=bind,src={args.semantic_models.resolve()},dst=/models/semantic,readonly",
            ]
            if gpu:
                container += ["--device", f"{device}:{device}:rw", "--group-add", str(metadata.st_gid)]
            container += [
                "--entrypoint", "/bin/bash", image, "-c",
                'source /opt/ros/jazzy/setup.bash && source /opt/rpp/setup.bash && exec "$@"',
                "gpu-model-tests", "timeout", "-k", "10", str(timeout - 15), *command,
            ]
            start = time.monotonic()
            result = subprocess.run(container, capture_output=True, text=True, timeout=timeout)
            (output / f"{label}.log").write_text(result.stdout + result.stderr)
            if result.returncode:
                raise RuntimeError(f"{label} failed: {(result.stdout + result.stderr)[-2000:]}")
            report["checks"][label] = {"passed": True, "wall_seconds": time.monotonic() - start}
            print(f"PASS: {label}", flush=True)

        execute("gpu-device", "rpp-perception:0.1.0", [
            "/opt/openvino/bin/python", "/tests/gpu_device_probe.py", "--report", "/results/gpu-device.json",
        ], timeout=60)
        execute("no-device", "rpp-perception:0.1.0", [
            "/opt/openvino/bin/python", "/tests/gpu_device_probe.py", "--expect-unavailable",
            "--report", "/results/no-device.json",
        ], gpu=False, timeout=60)
        # Run the deployed YOLO26 OpenVINO IR model on CPU and GPU for parity comparison.
        for target in ("CPU", "GPU"):
            execute(f"semantic-{target.lower()}", "rpp-perception:0.1.0", [
                "/usr/bin/python3", "/tests/semantic_openvino_probe.py",
                "--model", "/models/semantic/yolo26x-seg-fp16-b1-1280x1280/yolo26x-seg.xml",
                "--device", target, "--imgsz", "1280",
                "--input-dir", "/replay",
                "--output", f"/results/semantic-{target.lower()}.json",
            ], gpu=target == "GPU")
        cpu = json.loads((output / "semantic-cpu.json").read_text())
        gpu = json.loads((output / "semantic-gpu.json").read_text())
        for predictions in (cpu, gpu):
            if not predictions:
                raise ValueError("Semantic model produced no detections for the recorded sample")
            for prediction in predictions:
                assert prediction["image_id"] in (1, 2, 3)
                assert 0 <= prediction["score"] <= 1 and np.isfinite(prediction["bbox"]).all()
        report["semantic_comparison"] = compare_detections(cpu, gpu)
        report["semantic_low_confidence_diagnostic"] = compare_detections(cpu, gpu, threshold=0.001)
        for image, expected in report["images"].items():
            current = json.loads(subprocess.run(
                ["docker", "image", "inspect", image], check=True, capture_output=True, text=True,
            ).stdout)[0]["Id"]
            if current != expected["id"]:
                raise RuntimeError(f"Image changed during test: {image}")
        report["passed"] = True
        return 0
    except (OSError, ValueError, RuntimeError, AssertionError, subprocess.SubprocessError) as error:
        report["error"] = str(error)
        print(f"GPU model tests failed: {error}", file=sys.stderr)
        return 1
    finally:
        report["test_cache_bytes"] = remove_test_cache(cache)
        report["test_cache_removed"] = True
        (output / "report.json").write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    raise SystemExit(main())
