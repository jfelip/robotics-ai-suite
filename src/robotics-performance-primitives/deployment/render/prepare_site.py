# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Seed editable site configuration from the exact release source revisions."""

import argparse
import copy
import json
from pathlib import Path
import subprocess
import sys

import yaml

from deployment.render.camera_config import ConfigurationError, load_mapping, render_camera_bundle
from deployment.render.rviz_layout import compressed_camera_view, release_manipulation_view
from deployment.render.source_manifest import load_manifest, resolve_revision


FILES = {
    "nodes/action-executor.yaml": ("executor", "action_chunk_executor/config/action_chunk_executor.yaml"),
    "nodes/manipulation.yaml": ("manipulation", "object-manipulation-primitives/config/manipulation_coordinator.yaml"),
    "nodes/mode-manager.yaml": ("manipulation", "object-manipulation-primitives/config/mode_orchestrator.yaml"),
    "nodes/scene-geometry.yaml": ("tsdf", "tsdf_esdf_ros/config/filtered_esdf_pipeline.yaml"),
    "nodes/controllers.yaml": ("robot", "panda_umi_description/config/fr3_controllers.yaml"),
    "nodes/gripper.yaml": ("robot", "franka_continuous_gripper/config/franka_continuous_gripper.yaml"),
    "pi05_deployment.yaml": ("vla_runtime", "src/fr3_vla/config/pi05_deployment.example.yaml"),
    "pi05_runtime.yaml": ("vla_runtime", "src/fr3_vla/config/pi05_runtime.yaml"),
    "ui/robot.rviz": ("robot", "panda_umi_demo.rviz"),
    "ui/manipulation.rviz": ("manipulation", "object-manipulation-primitives/config/manipulation_operator.rviz"),
    "scene/pick_and_sort_scene.yaml": ("robot", "panda_umi_description/config/pick_and_sort_scene.yaml"),
    # Read for simulated sites only (see simulated_calibration); the bundle does not keep it.
    "calibration/sim-source.yaml": ("online_calibration", "config/online_camera_calibration_sim.yaml"),
}

# Seeded from this workspace for sites that import the named source: the release rig values.
WORKSPACE_FILES = {
    "calibration/online.yaml": ("online_calibration", "config/calibration/online.yaml"),
}


MONITOR_PLUGIN_PREFIX = "rpp_system_monitor_rviz/"


def without_monitor_plugin(text: str) -> str:
    """Remove the system monitor's panel and overlays from an RViz config, as the release ships no monitor."""
    config = yaml.safe_load(text)

    def keep(entries):
        return [entry for entry in entries if not (
            isinstance(entry, dict) and str(entry.get("Class", "")).startswith(MONITOR_PLUGIN_PREFIX))]

    def strip(displays):
        kept = keep(displays)
        for entry in kept:
            if isinstance(entry, dict) and "Displays" in entry:
                entry["Displays"] = strip(entry["Displays"])
        return kept

    config["Panels"] = keep(config["Panels"])
    config["Visualization Manager"]["Displays"] = strip(config["Visualization Manager"]["Displays"])
    return yaml.safe_dump(config, sort_keys=False)


SIMULATED_CAMERA_ROLES = ("front_yn", "back_yn", "back_yp", "front_yp")
# With timestamp-buffered mask matching in tsdf_esdf_field_stream, simulated
# captures align to the nearest 60 Hz mask (<= 8.3 ms nominal).
SIMULATED_CAPTURE_SKEW_MS = 50.0


def simulated_calibration(simulation: dict, production: dict) -> dict:
    """Online calibration input for the simulator: its cameras, frames and tags.

    The simulation config of the calibration repository lists three cameras. The fourth role
    comes from the release rig config (config/calibration/online.yaml), and every camera uses
    the `{role}_link` frame; the calibration publishes its accepted transforms with that frame
    as the child, on /tf_static. The simulated pole cameras are scene bodies that put nothing
    on TF, so, as on the real robot, the calibration is the only source of their frames.
    Serials come from the camera registry, so the entries here only carry names, topics and
    frames.
    """
    by_name = {camera["name"]: dict(camera) for camera in simulation["cameras"]}
    for camera in production["cameras"]:
        by_name.setdefault(camera["name"], dict(camera))
    encoding = simulation["cameras"][0]["expected_encoding"]
    cameras = []
    for role in SIMULATED_CAMERA_ROLES:
        if role not in by_name:
            raise ConfigurationError(f"Simulation calibration has no camera for role {role}")
        camera = copy.deepcopy(by_name[role])
        camera["link_frame"] = f"{role}_link"
        # The simulator publishes one encoding for every camera; the calibration checks it per camera.
        camera["expected_encoding"] = encoding
        cameras.append(camera)
    document = copy.deepcopy(simulation)
    document["cameras"] = cameras
    document["tf_policy"] = {**document.get("tf_policy", {}), "accepted_topic": "/tf_static"}
    return document


POLE_CAMERA_URDF = "pole_camera_"


def pole_camera_bodies(scene_text: str) -> list:
    """Names of the scene bodies that are pole cameras (urdf/objects/pole_camera_<role>.urdf).

    The guardrails already have the poles from the real-IK URDF; the simulator's copies are
    left out of the static colliders, so a test can move them without moving an obstacle.
    """
    scene = yaml.safe_load(scene_text) or {}
    return [body["name"] for body in scene.get("bodies", [])
            if POLE_CAMERA_URDF in str(body.get("urdf", ""))]


def canonicalize_controller_parameters(text: str) -> dict:
    """Merge legacy disjoint ROS wildcard blocks without losing controller data."""
    class ControllerLoader(yaml.SafeLoader):
        def construct_mapping(self, node, deep=False):
            result = {}
            for key_node, value_node in node.value:
                key = self.construct_object(key_node, deep=True)
                value = self.construct_object(value_node, deep=True)
                if key in result:
                    if (key != "/**" or not isinstance(value, dict)
                            or not isinstance(result[key], dict)
                            or result[key].keys() & value.keys()):
                        raise ConfigurationError(f"Conflicting controller configuration key: {key}")
                    result[key].update(value)
                else:
                    result[key] = value
            return result

    result = yaml.load(text, Loader=ControllerLoader)
    if not isinstance(result, dict):
        raise ConfigurationError("Controller configuration must be a mapping")
    return result


def pinned_commit(spec: dict) -> str:
    """Commit a pin resolves to in its checkout; the pin itself when the checkout is absent."""
    if not spec["path"].exists():
        return spec["revision"]
    return resolve_revision(spec["path"], spec["revision"])


def seed_files(sources: dict, deployment: Path) -> tuple[dict, list]:
    """Read the seeded files of the repositories a site imports; return them and the skipped ones.

    A site imports only its own repositories; its bundle omits the files of the others.
    """
    contents = {}
    skipped = []
    for destination, (name, filename) in FILES.items():
        spec = sources[name]
        repository = spec["path"]
        directory = spec["directory"]
        source_root = repository if directory == "." else repository / directory
        if not source_root.exists():
            skipped.append(destination)
            continue
        git_path = filename if directory == "." else f"{directory}/{filename}"
        contents[destination] = subprocess.run(
            ["git", "-C", str(repository), "show", f"{pinned_commit(spec)}:./{git_path}"],
            check=True, capture_output=True, text=True,
        ).stdout
    for destination, (name, filename) in WORKSPACE_FILES.items():
        spec = sources[name]
        source_root = spec["path"] if spec["directory"] == "." else spec["path"] / spec["directory"]
        if source_root.exists():
            contents[destination] = (deployment / filename).read_text(encoding="utf-8")
        else:
            skipped.append(destination)
    return contents, skipped


def prepare(sources_path: Path, output: Path, simulation: bool = False) -> None:
    """Create a new config bundle, leaving models, credentials and devices to the operator."""
    deployment = Path(__file__).resolve().parents[1]
    sources = load_manifest(sources_path).sources()
    contents, skipped = seed_files(sources, deployment)
    if "ui/robot.rviz" in contents:
        contents["ui/robot.rviz"] = without_monitor_plugin(contents["ui/robot.rviz"])
    if simulation:
        if "calibration/sim-source.yaml" not in contents or "calibration/online.yaml" not in contents:
            raise ConfigurationError("Simulated calibration needs the calibration repository")
        contents["calibration/online.yaml"] = yaml.safe_dump(simulated_calibration(
            yaml.safe_load(contents["calibration/sim-source.yaml"]),
            yaml.safe_load(contents["calibration/online.yaml"])), sort_keys=False)
    contents.pop("calibration/sim-source.yaml", None)
    if "pi05_deployment.yaml" in contents:
        pi05 = yaml.safe_load(contents["pi05_deployment.yaml"])
        pi05.update({"headless": True, "dry_run": not simulation, "auto_complete": True})
        contents["pi05_deployment.yaml"] = yaml.safe_dump(pi05, sort_keys=False)
    if "ui/robot.rviz" in contents and "ui/manipulation.rviz" in contents:
        dock_layout = (deployment / "config/ui/manipulation_dock_layout.yaml").read_text(encoding="utf-8")
        contents["ui/manipulation.rviz"] = release_manipulation_view(
            contents["ui/manipulation.rviz"], contents["ui/robot.rviz"], dock_layout)
        if simulation:
            contents["ui/manipulation.rviz"] = compressed_camera_view(contents["ui/manipulation.rviz"])
    contents["nodes/controllers.yaml"] = yaml.safe_dump(
        canonicalize_controller_parameters(contents["nodes/controllers.yaml"]), sort_keys=False,
    )
    output.mkdir(exist_ok=False)
    for filename, content in contents.items():
        path = output / "config" / filename
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(content)
    registry = load_mapping(deployment / "config/cameras.example.yaml")
    registry_path = output / "config/cameras.yaml"
    registry_path.write_text(yaml.safe_dump(registry, sort_keys=False))
    cameras = render_camera_bundle(registry_path)
    (output / "cameras").mkdir()
    for filename, data in cameras.items():
        (output / "cameras" / filename).write_text(yaml.safe_dump(data, sort_keys=False))
    # Unified static collider feed (env_to_colliders_node): real hardware uses the
    # simulator-free Cell config; simulation uses the full scene (including fixed props).
    env_colliders = {"env_to_colliders": {"ros__parameters": {
        "env_or_cell_config": (
            "/etc/rpp/config/scene/pick_and_sort_scene.yaml"
            if simulation else "pick_and_sort_cell/config/pick_and_sort_cell_scene.yaml"
        ),
        "target_services": ["/panda_umi_arm_peg"],
        "robot_name": "panda_umi",
        "robot_base_frame": "panda_umi_panda_base_link",
        "robot_urdf": (
            "panda_umi_description/urdf/panda_umi_sim.urdf"
            if simulation else "panda_umi_description/urdf/panda_umi_real_ik.urdf"
        ),
        "use_manifest_robot_pose": True,
        "excluded_objects": [""],
        "body_z_offsets_json": "{}" if simulation else '{"pick_and_sort_table": -0.0205}',
        "use_sim_time": bool(simulation),
    }}}
    (output / "config/nodes/env-colliders.yaml").write_text(
        yaml.safe_dump(env_colliders, sort_keys=False)
    )
    mode_path = output / "config/nodes/mode-manager.yaml"
    mode = load_mapping(mode_path)
    mode["mode_orchestrator"]["ros__parameters"]["use_sim_time"] = False
    mode_path.write_text(yaml.safe_dump(mode, sort_keys=False))
    executor_path = output / "config/nodes/action-executor.yaml"
    executor = load_mapping(executor_path)
    executor["action_chunk_executor"]["ros__parameters"]["prepare_on_start"] = False
    executor_path.write_text(yaml.safe_dump(executor, sort_keys=False))
    if simulation:
        # Enforce tight mask-to-capture alignment on simulated sites as well.
        scene_path = output / "config/nodes/scene-geometry.yaml"
        scene = load_mapping(scene_path)
        scene["tsdf_esdf_field_stream"]["ros__parameters"][
            "max_robot_mask_capture_skew_ms"] = SIMULATED_CAPTURE_SKEW_MS
        scene_path.write_text(yaml.safe_dump(scene, sort_keys=False))
    coordinator_path = output / "config/nodes/manipulation.yaml"
    coordinator = load_mapping(coordinator_path)
    coordinator["manipulation_coordinator"]["ros__parameters"].update({
        "action_chunk_motion_profile": "pd",
        "semantic_tracks_topic": "/multiview_semantic_surflet_fusion/tracks",
    })
    coordinator_path.write_text(yaml.safe_dump(coordinator, sort_keys=False))
    for directory in ("run/camera_shm", "state", "cache", "secrets"):
        (output / directory).mkdir(mode=0o700, parents=True, exist_ok=True)
    pinned = {name: {"revision": pinned_commit(spec), "directory": spec["directory"],
                     "files": spec["files"]}
              for name, spec in sources.items()}
    (output / "sources.json").write_text(json.dumps(pinned, indent=2) + "\n")
    if skipped:
        print("Skipped config for repositories this site does not import: " + ", ".join(skipped))
    print(f"Seeded {output}; supply approved DDS XML, models, GUI credentials and device mappings.")
    print("No robot processes were started. Review configuration before generating Compose.")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sources", type=Path,
                        default=Path(__file__).resolve().parents[1] / "runtime.sources.yaml")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--simulation", action="store_true",
                        help="seed the simulated calibration input instead of the production one")
    args = parser.parse_args(argv)
    try:
        prepare(args.sources, args.output, args.simulation)
        return 0
    except (ConfigurationError, OSError, ValueError, KeyError, subprocess.CalledProcessError) as error:
        print(f"Site preparation failed: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
