# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Run bounded pre-cutover checks and retain evidence; never start real hardware."""

import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

from deployment.render.source_manifest import load_manifest
from deployment.render.compose import PROFILES, SERVICES


def run_check(command, cwd: Path, logfile: Path, timeout=180, environment=None):
    """Capture complete failure evidence and fail immediately on an unsuccessful check."""
    with logfile.open("w") as stream:
        result = subprocess.run(command, cwd=cwd, env=environment, stdout=stream,
                                stderr=subprocess.STDOUT, timeout=timeout)
    if result.returncode:
        raise RuntimeError(f"Check failed ({result.returncode}): {command}; see {logfile}")


def junit_summary(path):
    # JUnit files are written by colcon test on this host, so they are local, trusted input.  # nosec B314: local robot or scene model file, not untrusted input
    root = ET.parse(path).getroot()  # nosec B314
    suites = [root] if root.tag == "testsuite" else list(root.iter("testsuite"))
    totals = {key: sum(int(suite.get(key, 0)) for suite in suites)
              for key in ("tests", "failures", "errors", "skipped")}
    if totals["tests"] == 0 or totals["failures"] or totals["errors"]:
        raise ValueError(f"Unsuccessful test evidence: {path}: {totals}")
    return totals


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sources", type=Path,
                        default=Path(__file__).resolve().parents[1] / "runtime.sources.yaml")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args(argv)
    root = Path(__file__).resolve().parents[2]
    output = args.output.resolve()
    output.mkdir(exist_ok=False)
    manifest = load_manifest(args.sources)
    repos = {name: spec["path"] for name, spec in manifest.sources().items()}
    report = {"passed": False, "scope": "offline-pre-cutover", "gpu_qualification": "skipped",
              "supervised_cutover": "not performed", "checks": {}, "source_revisions": {}}
    environment = dict(os.environ)
    environment.update(ROS_DOMAIN_ID="219", ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST")
    try:
        report["images"] = {}
        for family in sorted({SERVICES[name][0] for name in PROFILES["full"]}):
            tag = f"rpp-{family}:0.1.0"
            report["images"][family] = subprocess.run(
                ["docker", "image", "inspect", "--format", "{{.Id}}", tag],
                check=True, capture_output=True, text=True,
            ).stdout.strip()
        for name in ("manipulation", "executor", "robot", "camera_capture", "tsdf", "online_calibration"):
            report["source_revisions"][name] = subprocess.run(
                ["git", "-C", str(repos[name]), "rev-parse", "HEAD"],
                check=True, capture_output=True, text=True,
            ).stdout.strip()
        def in_image(family, workspace_dir, command, logfile, timeout=600, python="python3"):
            """Run a suite inside its deployment image, against the read-only workspace."""
            relative = workspace_dir.relative_to(root).as_posix()
            script = (f"source /opt/ros/jazzy/setup.bash && source /opt/rpp/setup.bash 2>/dev/null; "
                      f"cd /ws/{relative} && {command.replace('PYTHON', python)}")
            run_check(["docker", "run", "--rm", "-v", f"{root}:/ws:ro", "-v", f"{output}:/results",
                       "-e", "PYTHONDONTWRITEBYTECODE=1", "--entrypoint", "bash",
                       f"rpp-{family}:0.1.0", "-c", script],
                      root, logfile, timeout, environment)

        suites = [
            ("modes", "orchestration",
             manifest.source_dir("manipulation") / "object-manipulation-primitives", "python3",
             ["test/test_mode_orchestrator.py"]),
            ("executor", "orchestration",
             manifest.source_dir("executor") / "action_chunk_executor", "python3",
             ["test/test_action_chunk_executor_core.py",
              "test/test_action_chunk_executor_controller_switcher.py",
              "test/test_action_chunk_executor_node.py"]),
            ("robot-launch", "control", root / "deployment" / "tests", "python3",
             ["test_panda_robot_driver_real_launch.py"]),
            ("calibration", "calibration", root / "deployment" / "tests", "python3",
             ["test_online_camera_calibration_runtime.py",
              "test_online_camera_calibration_persistence.py"]),
            ("camera-capture", "capture", manifest.source_dir("camera_capture"), "python3",
             ["test/test_capture_launch.py"]),
        ]
        for name, family, cwd, python, files in suites:
            evidence = output / f"{name}.xml"
            files_arg = " ".join(files)
            in_image(family, cwd,
                     f"PYTHON -m pytest -q -p no:cacheprovider {files_arg} --junitxml=/results/{name}.xml",
                     output / f"{name}.log", python=python)
            report["checks"][name] = junit_summary(evidence)
            print(f"PASS: {name}", flush=True)
        run_check([sys.executable, "-m", "pytest", "-q", "deployment/tests",
                   f"--junitxml={output / 'deployment.xml'}"],
                  root, output / "deployment.log", environment=environment)
        report["checks"]["deployment"] = junit_summary(output / "deployment.xml")
        print("PASS: deployment", flush=True)
        queue_dir = manifest.source_dir("tsdf") / "tsdf_esdf_ros"
        in_image("perception",
                 queue_dir,
                 "g++ -std=c++17 -Wall -Wextra -Werror -I include test/bounded_camera_queue_test.cpp "
                 "-lgtest_main -lgtest -pthread -o /results/bounded-camera-queue-test && "
                 "/results/bounded-camera-queue-test --gtest_output=xml:/results/queue.xml",
                 output / "queue.log")
        report["checks"]["queue"] = junit_summary(output / "queue.xml")
        queue_test = output / "bounded-camera-queue-test"
        queue_test.unlink(missing_ok=True)
        in_image("perception",
                 root / "deployment" / "tests" / "robot_geometry_mask",
                 "cmake -S . -B /tmp/geometry-mask-build -DCMAKE_BUILD_TYPE=Release > /dev/null && "
                 "cmake --build /tmp/geometry-mask-build -j2 > /dev/null && "
                 "/tmp/geometry-mask-build/test_mask_point_cloud_conversion "
                 "--gtest_output=xml:/results/geometry-mask-conversion.xml && "
                 "/tmp/geometry-mask-build/test_robot_geometry_mask_core "
                 "--gtest_output=xml:/results/geometry-mask-core.xml",
                 output / "geometry-mask.log")
        geometry_mask = [junit_summary(output / f"geometry-mask-{part}.xml")
                         for part in ("conversion", "core")]
        report["checks"]["geometry-mask"] = {
            key: sum(part[key] for part in geometry_mask) for key in geometry_mask[0]}
        print("PASS: geometry-mask", flush=True)
        commands = [
            ("prepare-site", [sys.executable, "-m", "deployment.render.prepare_site",
                              "--sources", str(args.sources.resolve()),
                              "--output", str(output / "site")], 60),
            ("compose", [sys.executable, "-m", "deployment.qualify.compose_smoke",
                         "--site", str(output / "site")], 120),
            ("camera", [sys.executable, "-m", "deployment.qualify.camera_integration",
                        "--output", str(output / "camera")], 300),
            ("calibration-mask", [sys.executable, "-m", "deployment.qualify.camera_integration",
                                  "--with-calibration-mask",
                                  "--output", str(output / "calibration-mask")], 300),
        ]
        for name, command, timeout in commands:
            run_check(command, root, output / f"{name}.log", timeout, environment)
            report["checks"][name] = {"passed": True}
            if name in {"camera", "calibration-mask"}:
                details = json.loads((output / name / "report.json").read_text())
                assert details["passed"], name
                assert details["cleanup_succeeded"], name
            print(f"PASS: {name}", flush=True)
        for family, expected in report["images"].items():
            actual = subprocess.run(
                ["docker", "image", "inspect", "--format", "{{.Id}}", f"rpp-{family}:0.1.0"],
                check=True, capture_output=True, text=True,
            ).stdout.strip()
            if actual != expected:
                raise RuntimeError(f"Image changed during acceptance: {family}")
        report["passed"] = True
        return 0
    except (OSError, ValueError, RuntimeError, AssertionError, subprocess.SubprocessError) as error:
        report["error"] = str(error)
        print(error, file=sys.stderr)
        return 1
    finally:
        (output / "acceptance.json").write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    raise SystemExit(main())
