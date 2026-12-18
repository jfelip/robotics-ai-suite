# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Render the complete single-host runtime from explicit site YAML."""

import argparse
import json
from pathlib import Path
import re
import sys

import yaml

from deployment.render.camera_config import ConfigurationError, load_mapping


CONFIG = "/etc/rpp/config"
SERVICES = {
    "camera-capture": ("capture", [], [
        "ros2", "run", "rpp_camera_capture", "camera_capture_node", "--ros-args",
        "--params-file", "/etc/rpp/cameras/camera-capture.yaml",
    ]),
    "robot-hardware": ("control", [], [
        "ros2", "launch", "panda_umi_description", "robot_driver_real.launch.py",
    ]),
    "online-calibration": ("calibration", ["camera-capture", "robot-hardware"], [
        "ros2", "launch", "online_camera_calibration", "online_camera_calibration.launch.py",
        "config:=/etc/rpp/cameras/online-calibration.yaml",
    ]),
    "scene-geometry": ("perception", ["online-calibration", "robot-hardware"], [
        "ros2", "launch", "tsdf_esdf_ros", "filtered_esdf_pipeline.launch.py",
        f"config_file:={CONFIG}/nodes/scene-geometry.yaml",
        "robot_description_pkg:=panda_umi_description",
        "robot_description_file:=urdf/panda_umi.urdf.xacro",
        "tf_prefix:=panda_umi_",
    ]),
    "semantic-perception": ("perception", ["online-calibration"], [
        "ros2", "launch", "semantic_vision_ros", "semantic_perception.launch.py",
        "models_dir:=/models/semantic", "openvino_cache_dir:=/var/cache/rpp/semantic",
        "rviz:=false",
    ]),
    "constraint-control": ("control", ["robot-hardware", "scene-geometry", "env-colliders"], [
        "ros2", "launch", "generic_robot_description", "robot_ik.launch.py",
        "robot_config_pkg:=panda_umi_description",
        "start_env_colliders:=false",
    ]),
    "env-colliders": ("control", [], [
        "ros2", "run", "generic_robot_description", "env_to_colliders_node.py",
        "--ros-args", "--params-file", f"{CONFIG}/nodes/env-colliders.yaml",
    ]),
    "action-executor": ("orchestration", ["robot-hardware", "constraint-control"], [
        "ros2", "run", "action_chunk_executor", "action_chunk_executor_node", "--ros-args",
        "--params-file", f"{CONFIG}/nodes/action-executor.yaml",
    ]),
    "policy-cameras": ("capture", ["camera-capture", "robot-hardware"], [
        "ros2", "launch", "panda_umi_description", "cameras.launch.py",
        "deployment_config:=/etc/rpp/cameras/policy-camera-launch.yaml",
    ]),
    "pi05-policy": ("pi05", ["policy-cameras", "constraint-control"], [
        "/usr/local/bin/pi05-entrypoint", "--deployment-config", f"{CONFIG}/pi05_deployment.yaml",
    ]),
    "mode-manager": ("orchestration", ["robot-hardware", "constraint-control"], [
        "ros2", "run", "object_manipulation_primitives", "mode_orchestrator", "--ros-args",
        "--params-file", f"{CONFIG}/nodes/mode-manager.yaml",
    ]),
    "manipulation": ("orchestration", ["semantic-perception", "action-executor", "mode-manager"], [
        "ros2", "run", "object_manipulation_primitives", "manipulation_coordinator",
        "--ros-args", "--params-file", f"{CONFIG}/nodes/manipulation.yaml",
    ]),
    # One-shot: loads the FR3 impedance controller inactive after robot-hardware. It is behind the
    # fr3-spawn profile because a container that exits makes `up --wait` fail; bringup runs it once.
    "fr3-controllers": ("control", ["robot-hardware"], [
        "ros2", "launch", "franka_fr3_arm_controllers", "joint_impedance_spawn.launch.py",
    ]),
    "operator-ui": ("ui", ["robot-hardware"], [
        "ros2", "run", "rviz2", "rviz2", "-d", f"{CONFIG}/ui/manipulation.rviz",
    ]),
    # Opt-in viewer for looking at the robot: nothing depends on it, it depends on nothing,
    # and bring-up leaves it out. Start it with `up robot-viewer` after rendering with
    # `--profile robot-viewer`.
    "robot-viewer": ("ui", [], [
        "ros2", "run", "rviz2", "rviz2", "-d", f"{CONFIG}/ui/robot.rviz",
    ]),
}
PROFILES = {
    "full": set(SERVICES) - {"robot-viewer", "pi05-policy"},
    "vla": {"pi05-policy", "mode-manager", "action-executor", "fr3-controllers"},
    "manipulation": {"manipulation"},
    "visualization": {"operator-ui"},
    # The simulated demo: simulator, simulated ros2_control (robot-hardware), scene geometry,
    # semantic perception, IK, coordinator and its RViz panel. Only valid with hardware: simulated.
    "simulation": {"sim-scene", "robot-hardware", "env-colliders", "scene-geometry",
                   "semantic-perception", "constraint-control", "action-executor",
                   "mode-manager", "manipulation", "policy-cameras", "operator-ui"},
    # The simulated demo without the wrist camera streams: the same stack, no policy cameras.
    "sim-manipulation": {"sim-scene", "robot-hardware", "env-colliders", "scene-geometry",
                         "semantic-perception", "constraint-control", "action-executor",
                         "mode-manager", "manipulation", "operator-ui"},
    # Opt-in robot RViz (ESDF, TF, cameras); not part of bring-up.
    "robot-viewer": {"robot-viewer"},
}
SIM_SCENE = "sim-scene"
SIMULATED_ROBOT_HARDWARE_ARGV = [
    "ros2", "launch", "panda_umi_description", "sim_control.launch.py",
]
# The simulated scene stands in for the physical robot world and cameras when the site sets
# hardware: simulated; robot-hardware runs the simulated ros2_control stack on rpp-simulation.
SIMULATED_SERVICES = {
    SIM_SCENE: ("simulation", [], ["ros2", "launch", "panda_umi_description", "sim_scene.launch.py"]),
}
# The online calibration runs in simulation too: it consumes the simulated cameras, and
# its camera input comes from the simulator while robot TF comes from robot-hardware.
SIMULATED_REPLACES = ("camera-capture",)
# The simulator publishes /d405/d405/color/image_raw without SHM, so policy-cameras reads ROS Image.
SIMULATED_ARGUMENTS = {"policy-cameras": {"use_wrist_shm": False}}
SHM_CONSUMERS = {"camera-capture", "scene-geometry", "semantic-perception", "policy-cameras"}
GUI_SERVICES = {"operator-ui", "robot-viewer"}
FULL_STARTUP_DEPENDENCIES = {
    "robot-hardware": ("camera-capture",),
    "online-calibration": ("policy-cameras",),
    "operator-ui": ("scene-geometry", "semantic-perception"),
    "constraint-control": ("operator-ui",),
}


def _fields(value: dict, required: set[str], optional: set[str], label: str) -> None:
    if not isinstance(value, dict) or required - value.keys() or value.keys() - required - optional:
        raise ConfigurationError(f"{label}: missing or unknown fields")


def _accelerators(section) -> dict:
    """Host accelerator devices the site expects; preflight checks them against the host."""
    if section is None:
        return {}
    _fields(section, set(), {"gpu", "npu"}, "accelerators")
    declared = {}
    for kind, spec in section.items():
        _fields(spec, {"device", "group"}, {"required"}, f"accelerators.{kind}")
        device = spec["device"]
        if not isinstance(device, str) or not device.startswith("/dev/"):
            raise ConfigurationError(f"accelerators.{kind}.device must be a /dev path")
        if type(spec["group"]) is not int or spec["group"] < 0:
            raise ConfigurationError(f"accelerators.{kind}.group must be a numeric group id")
        required = spec.get("required", kind == "gpu")
        if type(required) is not bool:
            raise ConfigurationError(f"accelerators.{kind}.required must be true or false")
        declared[kind] = {"device": device, "group": spec["group"], "required": required}
    return declared


def _path(base: Path, value: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ConfigurationError("Mount paths must be nonempty strings")
    if "$" in value:
        raise ConfigurationError("Environment interpolation is not supported in mount paths")
    path = Path(value)
    return str((path if path.is_absolute() else base / path).resolve())


def _bind(source: str, target: str, readonly: bool = True) -> dict:
    return {"type": "bind", "source": source, "target": target, "read_only": readonly,
            "bind": {"create_host_path": False}}


def _is_nvidia_drm_device(device: str) -> bool:
    """Return True when a /dev/dri/renderD* path resolves to an NVIDIA GPU (PCI vendor 0x10de)."""
    if not device.startswith("/dev/dri/"):
        return False
    vendor_path = Path("/sys/class/drm") / Path(device).name / "device" / "vendor"
    try:
        return vendor_path.read_text().strip().lower() == "0x10de"
    except OSError:
        return False


def _nvidia_gpu_uuid(device: str) -> str | None:
    """Resolve a /dev/dri/renderD* NVIDIA node to its GPU UUID via /proc/driver/nvidia/gpus."""
    try:
        pci_addr = (Path("/sys/class/drm") / Path(device).name / "device").resolve().name
        info_path = Path("/proc/driver/nvidia/gpus") / pci_addr / "information"
        for line in info_path.read_text().splitlines():
            if line.startswith("GPU UUID:"):
                uuid = line.split(":", 1)[1].strip()
                if uuid:
                    return uuid
    except OSError:
        return None
    return None


def service_catalog(simulated: bool = False) -> dict:
    """Return the services of a deployment; sim-scene replaces capture and feeds robot-hardware."""
    if not simulated:
        return SERVICES
    catalog = dict(SIMULATED_SERVICES)
    for name, (family, dependencies, argv) in SERVICES.items():
        if name in SIMULATED_REPLACES:
            continue
        if name == "robot-hardware":
            catalog[name] = ("simulation", [SIM_SCENE], list(SIMULATED_ROBOT_HARDWARE_ARGV))
            continue
        if name == "env-colliders":
            catalog[name] = ("simulation", [], list(argv))
            continue
        mapped = []
        for dependency in dependencies:
            dependency = SIM_SCENE if dependency in SIMULATED_REPLACES else dependency
            if dependency not in mapped:
                mapped.append(dependency)
        catalog[name] = (family, mapped, argv)
    return catalog


def selected_services(profiles: list[str], simulated: bool = False) -> set[str]:
    """Expand explicit profiles to their dependency closure."""
    catalog = service_catalog(simulated)
    selected = set()
    for profile in profiles:
        if profile not in PROFILES:
            raise ConfigurationError(f"Unknown profile: {profile}")
        names = set(PROFILES[profile])
        if profile in {"simulation", "sim-manipulation"} and not simulated:
            raise ConfigurationError(f"Profile {profile} requires hardware: simulated")
        if simulated:
            names = {SIM_SCENE if name in SIMULATED_REPLACES else name for name in names}
            if profile == "full":
                names |= set(SIMULATED_SERVICES)
        selected.update(names)
    pending = list(selected)
    while pending:
        for dependency in catalog[pending.pop()][1]:
            if dependency not in selected:
                selected.add(dependency)
                pending.append(dependency)
    if simulated:
        # sim_control.launch.py already spawns joint_impedance_controller.
        selected.discard("fr3-controllers")
    return selected


def render(path: Path, output: Path, profiles: list[str]) -> tuple[dict, dict]:
    """Build Compose and runtime documents without starting any services."""
    site = load_mapping(path)
    _fields(site, {"schema_version", "project", "ros", "paths", "images", "user",
                   "services", "qualification"}, {"gui", "hardware", "development", "profiles", "image_families", "accelerators"}, "site")
    hardware = site.get("hardware", "real")
    if hardware not in {"real", "simulated"}:
        raise ConfigurationError("hardware must be real or simulated")
    simulated = hardware == "simulated"
    catalog = service_catalog(simulated)
    if type(site["schema_version"]) is not int or site["schema_version"] != 1:
        raise ConfigurationError("Unsupported site schema_version")
    if not isinstance(site["project"], str) or not re.fullmatch("[a-z][a-z0-9_-]*", site["project"]):
        raise ConfigurationError("Invalid Compose project name")
    _fields(site["qualification"], {"gpu"}, set(), "qualification")
    if site["qualification"]["gpu"] not in {"skipped", "model-only", "accepted-with-waivers"}:
        raise ConfigurationError("qualification.gpu must be skipped, model-only or accepted-with-waivers")
    ros = site["ros"]
    _fields(ros, {"domain_id", "middleware", "discovery_range", "dds_config"}, set(), "ros")
    if type(ros["domain_id"]) is not int or not 0 <= ros["domain_id"] <= 232:
        raise ConfigurationError("ros.domain_id must be an integer in [0, 232]")
    if ros["middleware"] != "rmw_cyclonedds_cpp":
        raise ConfigurationError("This release supports rmw_cyclonedds_cpp")
    if ros["discovery_range"] not in {"LOCALHOST", "SUBNET"}:
        raise ConfigurationError("Unsupported discovery range")
    paths = site["paths"]
    selected = selected_services(profiles, simulated)
    _fields(paths, {"config", "cameras", "camera_sockets", "state", "cache",
                    "semantic_models"} | ({"pi05_model"} if "pi05-policy" in selected else set()),
            {"pi05_model"} if "pi05-policy" not in selected else set(), "paths")
    host_paths = {key: _path(path.parent, value) for key, value in paths.items()}
    _fields(site["user"], {"uid", "gid"}, set(), "user")
    if any(type(value) is not int or value < 1 for value in site["user"].values()):
        raise ConfigurationError("Runtime uid/gid must be positive non-root integers")
    images = site["images"]
    families = {value[0] for name, value in catalog.items() if name != "pi05-policy"}
    if "pi05-policy" in selected:
        families.add("pi05")
    every_family = {value[0] for value in [*SERVICES.values(), *SIMULATED_SERVICES.values()]}
    _fields(images, families, every_family - families, "images")
    for image in images.values():
        if not isinstance(image, str) or not image or "$" in image or any(c.isspace() for c in image):
            raise ConfigurationError("Each image must be a nonempty image reference")
    if not isinstance(site["services"], dict) or site["services"].keys() - SERVICES.keys() - SIMULATED_SERVICES.keys():
        raise ConfigurationError("Unknown service configuration")
    shm_consumers = SHM_CONSUMERS | {SIM_SCENE}
    environment = {
        "ROS_DOMAIN_ID": str(ros["domain_id"]),
        "RMW_IMPLEMENTATION": ros["middleware"],
        "ROS_AUTOMATIC_DISCOVERY_RANGE": ros["discovery_range"],
        "CYCLONEDDS_URI": "file:///etc/rpp/dds.xml",
        "ROS_LOG_DIR": "/tmp/ros",
        "ROS_HOME": "/tmp/ros",
        "XDG_CACHE_HOME": "/tmp/cache",
        "XDG_RUNTIME_DIR": "/run/rpp",
        "PYTHONDONTWRITEBYTECODE": "1",
    }
    compose = {"name": site["project"], "services": {}}
    if simulated:
        compose["x-rpp-hardware"] = "simulated"
    accelerators = _accelerators(site.get("accelerators"))
    if accelerators:
        compose["x-rpp-accelerators"] = accelerators
    runtime = {"schema_version": 1, "environment": environment, "services": {}}
    for name, (family, dependencies, argv) in catalog.items():
        if name not in selected:
            continue
        settings = site["services"].get(name, {})
        _fields(settings, set(), {"cpuset", "devices", "groups", "accelerators", "launch_arguments"}, name)
        command = list(argv)
        arguments = settings.get("launch_arguments", {})
        if not isinstance(arguments, dict):
            raise ConfigurationError(f"{name}: launch_arguments must be a mapping")
        if arguments and command[:2] != ["ros2", "launch"]:
            raise ConfigurationError(f"{name}: use its native config file, not launch_arguments")
        sim_clock = simulated and name != SIM_SCENE and (
            command[0] == "ros2" or name == "pi05-policy"
        )
        if sim_clock and command[:2] == ["ros2", "launch"]:
            # The simulator drives /clock; every ROS service must follow it, whatever the
            # site shared with a real deployment says.
            arguments = {**arguments, "use_sim_time": True,
                         **(SIMULATED_ARGUMENTS.get(name, {}))}
        existing = {arg.split(":=", 1)[0] for arg in command if ":=" in arg}
        for key, value in arguments.items():
            if not re.fullmatch("[A-Za-z_][A-Za-z0-9_]*", key) or key in existing:
                raise ConfigurationError(f"{name}: invalid or conflicting launch argument {key}")
            if key in {"start_control_controllers", "home_on_start"} and value not in (False, "false"):
                raise ConfigurationError(f"{name}: automatic motion is prohibited")
            encoded = value if isinstance(value, str) else json.dumps(value, allow_nan=False)
            command.append(f"{key}:={encoded}")
        if sim_clock and command[:2] != ["ros2", "launch"]:
            if "--ros-args" not in command:
                command.append("--ros-args")
            command += ["-p", "use_sim_time:=true"]
        if simulated and name == "env-colliders":
            sim_scene_args = site["services"].get(SIM_SCENE, {}).get("launch_arguments", {})
            sim_scene_val = sim_scene_args.get("scene") if isinstance(sim_scene_args, dict) else None
            if isinstance(sim_scene_val, str) and sim_scene_val.strip():
                scene_param = sim_scene_val.strip()
                if "/" not in scene_param and not scene_param.startswith("package://"):
                    scene_param = f"panda_umi_description/config/{scene_param}"
                if "--ros-args" not in command:
                    command.append("--ros-args")
                command += ["-p", f"env_or_cell_config:={scene_param}"]
        if name == "robot-hardware" and not simulated:
            if arguments.get("start_control_controllers") is not False:
                raise ConfigurationError("robot-hardware requires start_control_controllers: false")
        runtime["services"][name] = {"argv": command}
        volumes = [
            _bind(str(output.resolve() / "runtime.json"), "/etc/rpp/runtime.json"),
            _bind(host_paths["config"], CONFIG),
            _bind(host_paths["cameras"], "/etc/rpp/cameras"),
            _bind(_path(path.parent, ros["dds_config"]), "/etc/rpp/dds.xml"),
        ]
        service = {
            "image": images[family], "network_mode": "host", "init": True,
            "user": f"{site['user']['uid']}:{site['user']['gid']}",
            "read_only": True, "cap_drop": ["ALL"],
            "security_opt": ["no-new-privileges:true"],
            "restart": "no", "stop_grace_period": "20s",
            "entrypoint": ["/opt/rpp-deploy/entrypoint.sh"],
            "command": [name], "volumes": volumes,
            "tmpfs": ["/tmp:rw,nosuid,nodev,size=512m", "/run/rpp:rw,nosuid,nodev,mode=0700,uid="
                      f"{site['user']['uid']},gid={site['user']['gid']}"],
            "logging": {"driver": "json-file", "options": {"max-size": "20m", "max-file": "3"}},
        }
        if name == "fr3-controllers":
            service["profiles"] = ["fr3-spawn"]
        if name == SIM_SCENE:
            # The robot description launch regenerates URDFs inside the package share.
            service["read_only"] = False
        if name == "robot-hardware" and not simulated:
            service["x-rpp-inactive-controller"] = {
                "name": arguments.get("arm_controller", "arm_forward_velocity_controller"),
                "manager": f"/{arguments.get('robot_ns', 'panda_umi')}/controller_manager",
            }
        if dependencies:
            service["depends_on"] = {
                dependency: {"condition": "service_started"} for dependency in dependencies
            }
        if name in shm_consumers:
            volumes.append(_bind(host_paths["camera_sockets"], "/run/rpp/camera_shm", False))
        if name in {"robot-hardware", "constraint-control"}:
            service["cap_add"] = ["SYS_NICE", "IPC_LOCK"]
            service["ulimits"] = {
                "rtprio": {"soft": 99, "hard": 99},
                "memlock": {"soft": -1, "hard": -1},
            }
        if name in {"semantic-perception", "pi05-policy"}:
            model = "pi05_model" if name == "pi05-policy" else "semantic_models"
            target = "/models/pi05" if name == "pi05-policy" else "/models/semantic"
            volumes += [_bind(host_paths[model], target),
                        _bind(host_paths["cache"], "/var/cache/rpp", False),
                        _bind(host_paths["state"], "/var/lib/rpp", False)]
        if name == "online-calibration":
            volumes.append(_bind(host_paths["state"], "/var/lib/rpp", False))
        if "cpuset" in settings:
            cpuset = settings["cpuset"]
            if not isinstance(cpuset, str) or not re.fullmatch(r"\d+(-\d+)?(,\d+(-\d+)?)*", cpuset):
                raise ConfigurationError(f"{name}: invalid CPU mask")
            if any("-" in part and int(part.split("-")[0]) > int(part.split("-")[1])
                   for part in cpuset.split(",")):
                raise ConfigurationError(f"{name}: reversed CPU range")
            service["cpuset"] = cpuset
        if "devices" in settings:
            if not isinstance(settings["devices"], list):
                raise ConfigurationError(f"{name}: devices must be an explicit list")
            for device in settings["devices"]:
                if (not isinstance(device, str) or not device.startswith("/dev/")
                        or ":" in device or ".." in Path(device).parts or "*" in device):
                    raise ConfigurationError(f"{name}: explicit /dev/ device paths required")
            service["devices"] = [f"{device}:{device}:rw" for device in settings["devices"]]
        if "groups" in settings:
            if not isinstance(settings["groups"], list) or any(
                type(group) is not int or group < 0 for group in settings["groups"]
            ):
                raise ConfigurationError(f"{name}: groups must be numeric host GIDs")
            service["group_add"] = [str(group) for group in settings["groups"]]
        if "accelerators" in settings:
            names = settings["accelerators"]
            if not isinstance(names, list) or any(
                    not isinstance(accel, str) or accel not in accelerators for accel in names):
                raise ConfigurationError(f"{name}: accelerators must name entries of the site's accelerators section")
            for accel in names:
                node = accelerators[accel]["device"]
                devices_out = service.setdefault("devices", [])
                if f"{node}:{node}:rw" not in devices_out:
                    devices_out.append(f"{node}:{node}:rw")
                groups_out = service.setdefault("group_add", [])
                group = str(accelerators[accel]["group"])
                if group not in groups_out:
                    groups_out.append(group)
        nvidia_nodes = [
            entry.split(":", 1)[0]
            for entry in service.get("devices", [])
            if _is_nvidia_drm_device(entry.split(":", 1)[0])
        ]
        if nvidia_nodes:
            uuids = []
            for node in nvidia_nodes:
                uuid = _nvidia_gpu_uuid(node)
                if not uuid:
                    raise ConfigurationError(
                        f"{name}: could not resolve NVIDIA GPU UUID for {node}; "
                        "ensure the NVIDIA driver is loaded and /proc/driver/nvidia/gpus is readable")
                if uuid not in uuids:
                    uuids.append(uuid)
            service["deploy"] = {"resources": {"reservations": {"devices": [
                {"driver": "nvidia", "device_ids": uuids, "capabilities": ["gpu"]}]}}}
        # sim-scene opens its viewer (show_gui) or the physics debug window (debug_gui).
        sim_window = name == SIM_SCENE and any(
            arguments.get(flag) in (True, "true") for flag in ("show_gui", "debug_gui"))
        if name in GUI_SERVICES or sim_window:
            gui = site.get("gui")
            _fields(gui, {"display", "xauthority", "x11_socket"},
                    set(), "gui")
            if not isinstance(gui["display"], str) or not gui["display"].strip():
                raise ConfigurationError("gui.display must be a nonempty string")
            runtime["services"][name].setdefault("environment", {}).update(
                DISPLAY=gui["display"], XAUTHORITY="/run/rpp/xauthority",
            )
            if name in {"robot-viewer", "operator-ui"}:
                runtime["services"][name]["environment"].update(
                    HOME="/tmp", QT_X11_NO_MITSHM="1",
                )
                if not (settings.get("devices") or settings.get("accelerators")):
                    runtime["services"][name]["environment"]["LIBGL_ALWAYS_SOFTWARE"] = "1"
            volumes += [_bind(_path(path.parent, gui["xauthority"]), "/run/rpp/xauthority"),
                        _bind(_path(path.parent, gui["x11_socket"]), "/tmp/.X11-unix")]
        compose["services"][name] = service
    if "full" in profiles:
        for name, predecessors in FULL_STARTUP_DEPENDENCIES.items():
            if name in compose["services"]:
                dependencies = compose["services"][name].setdefault("depends_on", {})
                for predecessor in predecessors:
                    if predecessor in compose["services"] and predecessor != name:
                        dependencies[predecessor] = {"condition": "service_started"}
    return compose, runtime


COMPOSE_HEADER = (
    "# Generated by deployment.render.compose. Do not edit by hand.\n"
    "# Start via `python3 -m deployment.operate.bringup --compose ... --execute\n"
    "# --confirm-exclusive-ownership` (or `./scripts/rpp_demo.py up` for simulation).\n"
    "# Plain `docker compose up` bypasses single-site exclusive-ownership checks,\n"
    "# host preflight, and inactive controller setup.\n"
)


def main(argv: list[str] | None = None) -> int:
    """Write a new bundle; never start, stop or replace runtime services."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--profile", choices=sorted(PROFILES), action="append")
    args = parser.parse_args(argv)
    try:
        if args.output.exists():
            raise ConfigurationError(
                f"{args.output} already exists. Rendering writes a new directory and never replaces one; "
                "choose a new --output path.")
        site_profiles = load_mapping(args.config.resolve()).get("profiles") or ["full"]
        compose, runtime = render(args.config.resolve(), args.output, args.profile or site_profiles)
        args.output.mkdir(exist_ok=False)
        rendered_compose = COMPOSE_HEADER + yaml.safe_dump(compose, sort_keys=False)
        (args.output / "compose.yaml").write_text(rendered_compose)
        (args.output / "runtime.json").write_text(json.dumps(runtime, indent=2, allow_nan=False) + "\n")
        print(f"Rendered {len(compose['services'])} services; no processes started. "
              "GPU test evidence and release acceptance remain distinct.")
        return 0
    except (ConfigurationError, OSError, ValueError) as error:
        print(f"Compose configuration error: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
