# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Save and benchmark a Gazebo world without ROS dependencies.

The ``save`` command calls Gazebo's native world-SDF service while the
integrated stack is running. The ``run`` command starts ``gz sim`` directly
from that saved SDF, allowing the integrated and standalone worlds to be
compared without ROS nodes or bridges.
"""

from __future__ import annotations

import argparse
import json
import math
import re
import signal
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path


DEFAULT_WORLD = "/world/rpp"
DEFAULT_SERVICE = "/world/rpp/generate_world_sdf"


def quaternion_to_rpy(quaternion: list[float]) -> tuple[float, float, float]:
    """Convert an [x, y, z, w] quaternion to roll, pitch, yaw."""
    x, y, z, w = quaternion
    sin_roll = 2.0 * (w * x + y * z)
    cos_roll = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sin_roll, cos_roll)
    sin_pitch = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sin_pitch) if abs(sin_pitch) >= 1 else math.asin(sin_pitch)
    sin_yaw = 2.0 * (w * z + x * y)
    cos_yaw = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(sin_yaw, cos_yaw)
    return roll, pitch, yaw


def save_world(service: str, output: Path, timeout_ms: int) -> None:
    """Save the live Gazebo world SDF through Gazebo Transport."""
    command = [
        "gz",
        "service",
        "-s",
        service,
        "--reqtype",
        "gz.msgs.SdfGeneratorConfig",
        "--reptype",
        "gz.msgs.StringMsg",
        "--timeout",
        str(timeout_ms),
        "--req",
        "global_entity_gen_config { resources_use_absolute_paths: { data: true } }",
    ]
    result = subprocess.run(command, check=False, capture_output=True, text=True)
    if result.returncode != 0:
        raise RuntimeError(result.stderr.strip() or result.stdout.strip())

    match = re.search(r'data:\s*"((?:\\.|[^"\\])*)"', result.stdout, re.DOTALL)
    if match is None:
        raise RuntimeError(f"Could not find SDF data in Gazebo response:\n{result.stdout}")
    escaped_sdf = match.group(1).replace("\\'", "'")
    sdf = bytes(escaped_sdf, encoding="utf-8").decode("unicode_escape")
    ET.fromstring(sdf)  # nosec B314: local robot or scene model file, not untrusted input
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(sdf, encoding="utf-8")
    print(f"Saved {len(sdf)} bytes to {output}")


def make_bare_world(source: Path, output: Path) -> None:
    """Remove RPP integration plugins while retaining Gazebo physics."""
    root = ET.fromstring(source.read_text(encoding="utf-8"))  # nosec B314: local robot or scene model file, not untrusted input
    world = root.find("world")
    if world is None:
        raise ValueError(f"No world element in {source}")
    keep_names = {
        "gz::sim::systems::Physics",
        "gz::sim::systems::UserCommands",
    }
    for plugin in list(world.findall("plugin")):
        if plugin.get("name") not in keep_names:
            world.remove(plugin)
    ET.indent(root, space="  ")
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(ET.tostring(root, encoding="unicode"), encoding="utf-8")
    print(f"Wrote bare world to {output}")


def assemble_world(template: Path, snapshot_dir: Path, output: Path) -> None:
    """Append captured body models to a world template."""
    root = ET.fromstring(template.read_text(encoding="utf-8"))  # nosec B314: local robot or scene model file, not untrusted input
    world = root.find("world")
    if world is None:
        raise ValueError(f"No world element in {template}")
    model_files = sorted(snapshot_dir.glob("*.sdf"))
    if not model_files:
        raise ValueError(f"No captured body SDF files in {snapshot_dir}")
    for model_file in model_files:
        model_root = ET.fromstring(model_file.read_text(encoding="utf-8"))  # nosec B314: local robot or scene model file, not untrusted input
        model = model_root.find("model")
        if model is None:
            raise ValueError(f"No model element in {model_file}")
        pose_file = model_file.with_suffix(".pose.json")
        pose = json.loads(pose_file.read_text(encoding="utf-8"))
        position = pose["position"]
        roll, pitch, yaw = quaternion_to_rpy(pose["orientation"])
        model_pose = model.find("pose")
        if model_pose is None:
            model_pose = ET.Element("pose")
            model.insert(0, model_pose)
        model_pose.text = "{} {} {} {} {} {}".format(
            *position, roll, pitch, yaw
        )
        world.append(model)
    ET.indent(root, space="  ")
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(ET.tostring(root, encoding="unicode"), encoding="utf-8")
    print(f"Assembled {len(model_files)} models into {output}")


def run_world(world: Path, duration: float, verbose: int) -> None:
    """Run a saved world headlessly and report wall-clock duration."""
    command = ["gz", "sim", "-s", "-r", "-v", str(verbose), str(world)]
    start = time.monotonic()
    process = subprocess.Popen(command)
    try:
        time.sleep(duration)
    finally:
        process.send_signal(signal.SIGINT)
        try:
            return_code = process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            process.kill()
            return_code = process.wait()
    elapsed = time.monotonic() - start
    print(f"world={world}")
    print(f"wall_seconds={elapsed:.3f}")
    print(f"exit_code={return_code}")


def build_parser() -> argparse.ArgumentParser:
    """Build the command-line parser."""
    parser = argparse.ArgumentParser(description=__doc__)
    subparsers = parser.add_subparsers(dest="command", required=True)

    save = subparsers.add_parser("save", help="Save a running Gazebo world")
    save.add_argument("output", type=Path)
    save.add_argument("--service", default=DEFAULT_SERVICE)
    save.add_argument("--timeout-ms", type=int, default=30000)

    bare = subparsers.add_parser("bare", help="Strip RPP plugins from a saved world")
    bare.add_argument("source", type=Path)
    bare.add_argument("output", type=Path)

    assemble = subparsers.add_parser(
        "assemble", help="Assemble captured spawn SDFs into a world"
    )
    assemble.add_argument("template", type=Path)
    assemble.add_argument("snapshot_dir", type=Path)
    assemble.add_argument("output", type=Path)

    run = subparsers.add_parser("run", help="Run a saved world without ROS")
    run.add_argument("world", type=Path)
    run.add_argument("--duration", type=float, default=30.0)
    run.add_argument("-v", "--verbose", type=int, default=1)
    return parser


def main() -> int:
    """Run the requested world benchmark operation."""
    args = build_parser().parse_args()
    try:
        if args.command == "save":
            save_world(args.service, args.output, args.timeout_ms)
        elif args.command == "bare":
            make_bare_world(args.source, args.output)
        elif args.command == "assemble":
            assemble_world(args.template, args.snapshot_dir, args.output)
        else:
            run_world(args.world, args.duration, args.verbose)
    except (OSError, RuntimeError, ValueError) as error:
        print(f"error: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
