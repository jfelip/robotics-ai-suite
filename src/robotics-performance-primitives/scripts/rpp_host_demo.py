# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Run the rendered simulated demo as host processes, the native counterpart of compose bring-up.

The stages, their arguments and their dependencies come from the rendered runtime.json of the
site. Container paths are mapped to a host layout under the workspace, so no root access is
needed. Bring-up follows deployment/operate/bringup.py: the simulated arm controller is awaited
in robot-hardware and only robot-hardware is recreated when it does not activate. The stages run
in tmux panes, grouped in the control, perception and management windows.
"""

import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import re
import shlex
import shutil
import subprocess
import sys
import time

import yaml

REPO_ROOT = Path(__file__).resolve().parent.parent
DDS_PROFILE = REPO_ROOT / "deployment" / "config" / "cyclonedds.xml"
VLA_CHUNK_VIEWER_CONFIG = (REPO_ROOT / "rpp" / "motion" / "fr3-vla" / "src" / "fr3_vla" / "config"
                           / "chunk_viewer.yaml")
VLA_RUNTIME_CONFIG = (REPO_ROOT / "rpp" / "motion" / "fr3-vla" / "src" / "fr3_vla" / "config"
                      / "pi05_runtime.yaml")
# The simulated gripper target is refreshed only while the gripper moves, so homing holds it for
# seconds. The simulation allows a longer target age than the hardware default (0.25 s).
SIM_GRIPPER_TARGET_TIMEOUT_S = 2.0
VLA_MODEL = Path.home() / "models" / "lerobot_pi05_droid_openvino"
# Draw the VLA chunks with the executor markers. Off by default: the viewer ticks at 250 Hz
# and starves the solver on the demo host, which the integration tests measure.
CHUNK_VIEWER = False
VLA_TASK = "pick up the apple and place it in the blue placement area"
SCENE_DEFAULT = "pick_and_sort_scene.yaml"
SCENE_PACKAGE_CONFIG = Path("panda_umi_description") / "config"
UI_PANE = "operator-ui"
SIM_PANE = "sim"
ROBOT_HARDWARE_PANE = "robot-hardware"
CONTROLLER_MANAGER = "/panda_umi/controller_manager"
ARM_CONTROLLER = "arm_forward_velocity_controller"
GRIPPER_CONTROLLER = "gripper_forward_position_controller"
BROADCASTER = "joint_state_broadcaster"
ACTIVATION_ORDER = [BROADCASTER, ARM_CONTROLLER, GRIPPER_CONTROLLER]
HARDWARE_COMPONENTS = ["panda_umi_arm_controller", "panda_umi_gripper_controller"]
ARM_WAIT_S = 15
ARM_POLL_S = 180
ARM_ATTEMPTS = 3
# Panes that need another pane started first (the depends_on of deployment/render/compose.py).
# Only these wait for their dependencies to settle; the other panes start at once.
PANE_NEEDS = {
    "robot-hardware": {"sim"},
    "tsdf": {"online-calibration"},
    "semantic": {"online-calibration"},
    "action-chunk": {"constrained-control"},
    "mode-manager": {"constrained-control"},
    "orchestrator": {"semantic", "action-chunk", "mode-manager"},
}
DEPENDENT_SETTLE_S = 1.5
INDEPENDENT_SETTLE_S = 0.5
RMEM_BYTES = 4194304
ROS_SETUP = "/opt/ros/jazzy/setup.bash"
SESSION_DEFAULT = "rpp-sim"

# Windows in order; each pane runs its rendered stages, or a special pane (controllers, vla-runtime).
LAYOUT = [
    ("control", [
        ("sim", ["sim-scene"]),
        ("robot-hardware", ["robot-hardware"]),
        ("controllers", []),
        ("constrained-control", ["env-colliders", "constraint-control"]),
        ("action-chunk", ["action-executor"]),
    ]),
    ("perception", [
        ("online-calibration", ["online-calibration"]),
        ("tsdf", ["scene-geometry"]),
        ("semantic", ["semantic-perception"]),
    ]),
    ("management", [
        ("mode-manager", ["mode-manager"]),
        ("orchestrator", ["manipulation"]),
        ("operator-ui", ["operator-ui"]),
        ("vla-tui", ["camera-shm", "camera-wrist", "vla-runtime", "vla-chunk-viewer"]),
    ]),
]
# Stages that are not rendered services: the VLA runtime and the compressed camera streams it reads.
HOST_STAGES = {"vla-runtime", "vla-chunk-viewer", "camera-shm", "camera-wrist"}
# Camera-consuming nodes whose input transport is selectable: "shm" reads shared memory of a
# host-local producer, "image" reads sensor_msgs/Image topics, and "compressed" reads JPEG colour
# (and RVL depth only when --depth-compression=rvl is enabled), crossing hosts cleanly.
TRANSPORT_NODES = ("tsdf", "semantic", "calibration", "compressor", "vla")
TRANSPORT_MODES = ("shm", "image", "compressed")
DEPTH_COMPRESSION_MODES = ("none", "rvl")
# Launch arguments that carry the transport of a rendered stage.
TRANSPORT_LAUNCH_ARGS = {"scene-geometry": "tsdf", "semantic-perception": "semantic"}
# Extra launch arguments of a rendered stage outside shm mode: SHM depth relays to
# aligned_depth_to_color do not run, so consumers read the native /<camera>/depth/image_raw topic.
NON_SHM_LAUNCH_ARGS = {
    "tsdf": "depth_image_topic_pattern:=/{camera_id}/depth/image_raw",
    "semantic": "depth_stream:=depth",
}
VLA_WRIST_RAW = "/d405/d405/color/image_raw"
RENDERED_STAGES = [stage for _, panes in LAYOUT for _, members in panes for stage in members
                   if stage not in HOST_STAGES]


def transport_of(args, node):
    """The selected input transport of a camera-consuming node.

    Defaults to shm on the simulator's host, and to compressed when the simulator runs elsewhere,
    since shared memory does not cross hosts and raw images take most of the link.
    """
    return args.transport.get(node, "compressed" if args.sim_host else "shm")


def depth_transport_of(args, node):
    """The effective depth transport for a depth-consuming node.

    Depth stays uncompressed (image) by default in compressed mode unless RVL compression is
    explicitly enabled via --depth-compression rvl.
    """
    mode = transport_of(args, node)
    if mode != "compressed":
        return mode
    return "compressed" if args.depth_compression == "rvl" else "image"


def parse_transport(items):
    """Parse MODE (uniform) or NODE=MODE options into a dict; invalid values stop the launch."""
    selected = {}
    for item in items:
        if "=" not in item:
            if item not in TRANSPORT_MODES:
                fail(f"--transport expects MODE in {TRANSPORT_MODES} or NODE=MODE, got {item!r}")
            for node in TRANSPORT_NODES:
                selected[node] = item
            continue
        node, _, mode = item.partition("=")
        if node not in TRANSPORT_NODES or mode not in TRANSPORT_MODES:
            fail(f"--transport expects MODE or NODE=MODE with NODE in {TRANSPORT_NODES} and "
                 f"MODE in {TRANSPORT_MODES}, got {item!r}")
        selected[node] = mode
    return selected


def wrist_input_format(args):
    """Input format of the wrist compressor: its compressed transport follows the compressor."""
    return "compressed" if transport_of(args, "compressor") == "compressed" else "image"


def model_image_keys(model_dir):
    """Camera keys of the VLA model's image inputs, in the model's input order."""
    manifest = json.loads((Path(model_dir) / "manifest.json").read_text(encoding="utf-8"))
    features = manifest["model"]["input_features"]
    return [feature["init_args"]["name"].removeprefix("images.") for feature in features
            if feature["init_args"]["name"].startswith("images.")]


def fail(message):
    print(f"[rpp-demo] error: {message}", file=sys.stderr)
    sys.exit(1)


def info(message):
    stamp = time.strftime("%H:%M:%S")
    print(f"[rpp-demo {stamp}] {message}", flush=True)


def shell(command, timeout=60):
    """Run a ROS command on the demo's DDS domain and return its stdout, or an empty string."""
    try:
        result = subprocess.run(
            ["bash", "-c", f"source {ROS_SETUP} && source {WS}/install/setup.bash && "
                           f"source {DDS_ENV} && {command}"],
            capture_output=True, text=True, timeout=timeout)
    except subprocess.TimeoutExpired:
        return ""
    return result.stdout


def tmux(*args):
    return subprocess.run(["tmux", *args], capture_output=True, text=True)


def session_exists(session):
    return tmux("has-session", "-t", session).returncode == 0


def pane_for(session, name):
    out = tmux("list-panes", "-s", "-t", session, "-F", "#{pane_id} #{@stage}").stdout
    for line in out.splitlines():
        pane, _, stage = line.partition(" ")
        if stage.strip() == name:
            return pane
    return None


def all_panes(session):
    return tmux("list-panes", "-s", "-t", session, "-F", "#{pane_id}").stdout.split()


def pane_pid(pane):
    out = tmux("display-message", "-p", "-t", pane, "#{pane_pid}").stdout.strip()
    return int(out) if out.isdigit() else None


def descendants(pid):
    found = []
    children = subprocess.run(["ps", "-o", "pid=", "--ppid", str(pid)],
                              capture_output=True, text=True).stdout.split()
    for child in children:
        found.append(int(child))
        found.extend(descendants(int(child)))
    return found


def alive(pid):
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    return True


def stop_pane(pane):
    """Interrupt a pane's processes so the launches shut their nodes down cleanly."""
    pid = pane_pid(pane)
    pids = descendants(pid) if pid else []
    for child in pids:
        try:
            os.kill(child, 2)
        except ProcessLookupError:
            pass
    for _ in range(40):
        if not any(alive(child) for child in pids):
            break
        time.sleep(2)


def controller_state(name):
    out = shell(f"timeout 20 ros2 control list_controllers -c {CONTROLLER_MANAGER}", timeout=30)
    for line in out.splitlines():
        parts = line.split()
        if parts and parts[0] == name:
            return parts[-1]
    return "unknown"


def activate_missing():
    """Bring the simulated hardware and controllers up, as far as they are not up yet.

    The hardware components start unconfigured, the controllers must be configured before they
    activate, and the spawners try only once, so the activation is repeated here.
    """
    for hardware in HARDWARE_COMPONENTS:
        shell(f"timeout 40 ros2 control set_hardware_component_state {hardware} active "
              f"-c {CONTROLLER_MANAGER}", timeout=60)
    missing = []
    for name in ACTIVATION_ORDER:
        state = controller_state(name)
        if state == "unconfigured":
            shell(f"timeout 40 ros2 control set_controller_state {name} inactive "
                  f"-c {CONTROLLER_MANAGER}", timeout=60)
        if state != "active":
            missing.append(name)
    if missing:
        shell(f"timeout 40 ros2 control switch_controllers -c {CONTROLLER_MANAGER} "
              f"--activate {' '.join(missing)} --best-effort", timeout=60)


def read_rmem():
    return int(Path("/proc/sys/net/core/rmem_max").read_text())


def preflight(args, runtime):
    if not Path(ROS_SETUP).exists():
        fail(f"ROS 2 Jazzy is missing: {ROS_SETUP}")
    for path, what in [
        (WS / "install" / "setup.bash", "workspace install (run scripts/rpp_host_install.sh)"),
        (WS / ".venv" / "bin" / "activate", "workspace venv (run scripts/rpp_host_install.sh)"),
        (args.site / "rendered" / "runtime.json", "rendered runtime.json for the site"),
        (args.site / "models" / "semantic", "semantic models directory"),
        (args.site / "bundle" / "config", "site config bundle"),
        (DDS_PROFILE, "CycloneDDS profile in the repository"),
        (VLA_RUNTIME_CONFIG, "fr3_vla runtime configuration"),
        (VLA_CHUNK_VIEWER_CONFIG, "fr3_vla chunk viewer configuration"),
        (VLA_MODEL / "pi05.xml", "Pi0.5 OpenVINO model"),
    ]:
        if not path.exists():
            fail(f"missing {what}: {path}")
    if shutil.which("tmux") is None:
        fail("tmux is required for the stage panes")
    if read_rmem() < RMEM_BYTES:
        fail(f"net.core.rmem_max is {read_rmem()}, below {RMEM_BYTES}. Re-run "
             "scripts/rpp_host_install.sh, or set it with sysctl as root.")
    if not args.no_ui and not args.display:
        fail("no display for the operator panel: set DISPLAY, or pass --no-ui")
    for stage in RENDERED_STAGES:
        if stage not in runtime["services"]:
            fail(f"stage {stage} is not in the rendered runtime.json")


def host_layout(args):
    """Create the host directories and the mapped copies of the site configuration."""
    host = WS / "host"
    for sub in ["run", "logs/ros", "cache/xdg", "state", "bin", "opt/share", "vla"]:
        (host / sub).mkdir(parents=True, exist_ok=True)
    # Without this marker colcon finds the package.xml copies under opt/share as duplicates.
    (host / "COLCON_IGNORE").touch()
    (host / "run").chmod(0o700)
    for name in ["config", "cameras"]:
        target = host / name
        if target.exists():
            shutil.rmtree(target)
        shutil.copytree(args.site / "bundle" / name, target)
    for path in (host / "config").rglob("*"):
        if path.is_file() and path.suffix in {".yaml", ".yml", ".rviz", ".xml", ".urdf", ".txt"}:
            text = path.read_text()
            path.write_text(text.replace("/etc/rpp/config", str(host / "config"))
                            .replace("/etc/rpp/cameras", str(host / "cameras")))
    for pkg_share in (WS / "install").glob("*/share/*"):
        link = host / "opt" / "share" / pkg_share.name
        if link.is_symlink():
            link.unlink()
        link.symlink_to(pkg_share)
    shutil.copyfile(DDS_PROFILE, host / "dds.xml")
    model_cameras = model_image_keys(VLA_MODEL)
    # The VLA model reads its back colour cameras from the shared-memory colour streams, compressed
    # here. Its wrist camera is a raw ROS image topic that the VLA reads as a compressed topic.
    shm_cameras = [cam for cam in model_cameras if cam.startswith("back_")]
    compressor = {"shm_image_compressor": {"ros__parameters": {
        "input_transport": transport_of(args, "compressor"),
        "camera_names": shm_cameras,
        "region_topics": [f"/{cam}/color/shm/region" for cam in shm_cameras],
        "frame_topics": [f"/{cam}/color/shm/frame" for cam in shm_cameras],
        "image_topics": [f"/{cam}/color/image_raw" for cam in shm_cameras],
        "output_topics": [f"/{cam}/color/image_raw_c/compressed" for cam in shm_cameras],
        "output_width": 320,
        "output_height": 180,
        "png_compression": 3,
    }}}
    (host / "vla" / "shm_compressor.yaml").write_text(json.dumps(compressor, indent=2))
    select_scene(args, host)
    runtime_config = host / "vla" / "runtime.yaml"
    vla_config = yaml.safe_load(VLA_RUNTIME_CONFIG.read_text(encoding="utf-8"))
    vla_config["gripper"]["targets"]["target_timeout_s"] = SIM_GRIPPER_TARGET_TIMEOUT_S
    vla_config["image_transport"] = transport_of(args, "vla")
    for key in ("cameras", "image_topics"):
        missing = [cam for cam in model_cameras if cam not in vla_config[key]]
        if missing:
            fail(f"the VLA model takes cameras {missing} that the runtime config does not map")
        vla_config[key] = {cam: vla_config[key][cam] for cam in model_cameras}
    runtime_config.write_text(yaml.safe_dump(vla_config, sort_keys=False))
    calibration = host / "cameras" / "online-calibration.yaml"
    if calibration.is_file():
        calib = yaml.safe_load(calibration.read_text(encoding="utf-8"))
        mode = transport_of(args, "calibration")
        calib.setdefault("input_policy", {})["image_transport"] = mode
        if mode == "shm":
            # The simulator's shared-memory colour stream is bgra8; its image topics are rgb8.
            for camera in calib.get("cameras", []):
                camera["expected_encoding"] = "bgra8"
        calibration.write_text(yaml.safe_dump(calib, sort_keys=False))
    deployment = host / "vla" / "deployment.yaml"
    deployment.write_text("\n".join([
        "schema_version: 1",
        f"runtime_config: {runtime_config}",
        f"model: {VLA_MODEL}",
        f"task: {json.dumps(args.vla_task)}",
        "device: GPU",
        "headless: false",
        f"dry_run: {'false' if args.vla_engage else 'true'}",
        "",
    ]))
    return host


def scene_file(args, host):
    """Host path of the selected scene: the site bundle's copy, else the installed one."""
    name = args.scene if args.scene.endswith(".yaml") else f"{args.scene}_scene.yaml"
    bundled = host / "config" / "scene" / name
    if bundled.is_file():
        return bundled
    installed = WS / "install" / "share" / SCENE_PACKAGE_CONFIG / name
    if not installed.is_file():
        installed = next(WS.glob(f"install/*/share/{SCENE_PACKAGE_CONFIG}/{name}"), installed)
    if not installed.is_file():
        fail(f"scene {args.scene} is neither in the site bundle nor installed")
    return installed


def select_scene(args, host):
    """Point env_to_colliders at the selected simulation scene."""
    args.scene_path = scene_file(args, host)
    colliders = host / "config" / "nodes" / "env-colliders.yaml"
    if colliders.is_file():
        data = yaml.safe_load(colliders.read_text()) or {}
        params = data.setdefault("env_to_colliders", {}).setdefault("ros__parameters", {})
        params["env_or_cell_config"] = str(args.scene_path)
        colliders.write_text(yaml.safe_dump(data, sort_keys=False))


def path_map(args, host):
    return [
        ("/etc/rpp/config", str(host / "config")),
        ("/etc/rpp/cameras", str(host / "cameras")),
        ("/etc/rpp/dds.xml", str(host / "dds.xml")),
        ("/models/semantic", str(args.site / "models" / "semantic")),
        ("/var/cache/rpp", str(host / "cache")),
        ("/var/lib/rpp", str(host / "state")),
        ("/run/rpp", str(host / "run")),
        ("/opt/rpp", str(host / "opt")),
    ]


def map_path(text, mapping):
    for container, host_path in mapping:
        text = text.replace(container, host_path)
    return text


def shell_quote(text):
    if re.fullmatch(r"[A-Za-z0-9_./:=+,@%-]+", text):
        return text
    return "'" + text.replace("'", "'\\''") + "'"


def write_wrapper(name, body, host, args):
    """Write the launch script of one pane: the ROS environment, then the body."""
    script = "\n".join([
        "#!/usr/bin/env bash",
        f"source {ROS_SETUP}",
        f"source {WS / '.venv' / 'bin' / 'activate'}",
        f"source {WS / 'install' / 'setup.bash'}",
        f"source {DDS_ENV}",
        f"export ROS_LOG_DIR={host / 'logs' / 'ros'}",
        f"export ROS_HOME={host}",
        f"export XDG_RUNTIME_DIR={host / 'run'}",
        f"export XDG_CACHE_HOME={host / 'cache' / 'xdg'}",
        f"export DISPLAY={args.display}",
        f"export XAUTHORITY={args.xauthority}",
        "export PYTHONDONTWRITEBYTECODE=1",
        body,
        "",
    ])
    path = host / "bin" / f"{name}.sh"
    path.write_text(script)
    path.chmod(0o755)
    return path


def wrapper_bodies(runtime, mapping, host, args):
    """The launch body of every pane's stages, keyed by stage name."""
    bodies = {}
    for stage in RENDERED_STAGES:
        argv = [map_path(arg, mapping) for arg in runtime["services"][stage]["argv"]]
        if stage == "sim-scene":
            sim_mode = transport_of(args, "semantic")
            compress_depth = "true" if (
                sim_mode == "compressed" and args.depth_compression == "rvl"
            ) else "false"
            drop = {"camera_transport", "compress_depth", "depth_format", "publish_compressed"}
            argv = [arg for arg in argv if arg.split(":=", 1)[0] not in drop]
            argv = [f"scene:={args.scene_path}" if arg.startswith("scene:=") else arg
                    for arg in argv]
            argv.extend([
                f"camera_transport:={sim_mode}",
                f"compress_depth:={compress_depth}",
                "depth_format:=rvl",
            ])
        if stage == "env-colliders":
            argv = [
                f"env_or_cell_config:={args.scene_path}"
                if arg.startswith("env_or_cell_config:=") else arg
                for arg in argv
            ]
        if stage in TRANSPORT_LAUNCH_ARGS:
            node = TRANSPORT_LAUNCH_ARGS[stage]
            mode = transport_of(args, node)
            depth_mode = depth_transport_of(args, node)
            if node == "tsdf":
                argv.append(f"image_transport:={depth_mode}")
            else:
                argv.append(f"image_transport:={mode}")
                argv.append(f"depth_image_transport:={depth_mode}")
            if mode != "shm":
                argv.append(NON_SHM_LAUNCH_ARGS[node])
        if stage == "semantic-perception":
            overrides = {
                "device": args.semantic_device,
                "model_size": args.semantic_model_size,
                "imgsz": str(args.semantic_imgsz) if args.semantic_imgsz is not None else None,
            }
            for key, val in overrides.items():
                if val is not None:
                    argv = [arg for arg in argv if not arg.startswith(f"{key}:=")]
                    argv.append(f"{key}:={val}")
        bodies[stage] = "exec " + " ".join(shell_quote(arg) for arg in argv)
    bodies["controllers"] = (
        "while true; do clear; date; "
        f"ros2 control list_controllers -c {CONTROLLER_MANAGER} 2>&1; sleep 10; done")
    bodies["camera-shm"] = (
        "exec ros2 run rpp_camera_shm shm_image_compressor --ros-args "
        f"--params-file {host / 'vla' / 'shm_compressor.yaml'}")
    bodies["camera-wrist"] = (
        "exec ros2 run rpp_camera_shm image_resize_compressor --ros-args "
        f"-p input_topic:={VLA_WRIST_RAW} "
        f"-p output_topic:={VLA_WRIST_RAW.rsplit('/', 1)[0]}/image_raw_c/compressed "
        f"-p input_format:={wrist_input_format(args)} "
        "-p output_width:=320 -p output_height:=180 -p png_compression:=3")
    # Visualization-only executor: draws the VLA chunks in the executor's RViz markers.
    bodies["vla-chunk-viewer"] = (
        f"exec {viewer_cpu_prefix()}ros2 run action_chunk_executor action_chunk_executor_node --ros-args "
        f"--params-file {VLA_CHUNK_VIEWER_CONFIG} -r __node:=vla_chunk_viewer "
        "-p robot_urdf:=$(ros2 pkg prefix panda_umi_description)"
        "/share/panda_umi_description/urdf/panda_umi_sim.urdf")
    vla_env_line = (
        f"export RPP_VLA_LATENCY_LOG={shlex.quote(str(args.vla_latency_log))}\n"
        if getattr(args, "vla_latency_log", None) else ""
    )
    bodies["vla-runtime"] = (
        f"{vla_env_line}exec python -c \"import sys; from fr3_vla.pi05_leader_runtime import main; "
        f"sys.argv = ['pi05_leader_runtime', '--deployment-config', '{host / 'vla' / 'deployment.yaml'}']; "
        "sys.exit(main())\"")
    return {stage: write_wrapper(stage, body, host, args) for stage, body in bodies.items()}


def viewer_cpu_prefix() -> str:
    """Pin the chunk viewer to the cores above the solver's (cores 4-11 on the demo host).

    The viewer ticks at 250 Hz and costs about two-thirds of a core, so it stays off the
    solver's cores. Hosts with fewer than 16 cores run it unpinned.
    """
    count = os.cpu_count() or 0
    if count < 16:
        return ""
    return f"taskset -c {count - 4}-{count - 1} "


def pane_command(members, wrappers):
    if len(members) == 1:
        return f"bash {wrappers[members[0]]}; echo STAGE_EXITED=$?; read -r _"
    parts = " & ".join(f"bash {wrappers[m]}" for m in members)
    return f"bash -c '{parts} & wait'; echo STAGE_EXITED=$?; read -r _"


def pane_members(name):
    for _, panes in LAYOUT:
        for pane_name, members in panes:
            if pane_name == name:
                return [m for m in members if m != "vla-chunk-viewer" or CHUNK_VIEWER]
    fail(f"unknown pane {name}")


def attach_pane(pane, name, host):
    tmux("set-option", "-p", "-t", pane, "@stage", name)
    tmux("pipe-pane", "-o", "-t", pane, f"cat >> {host / 'logs' / (name + '.log')}")


def start_pane(session, window, name, command, host, first_in_window, first_session=False):
    target = f"{session}:{window}"
    if first_in_window and first_session:
        pane = tmux("new-session", "-d", "-s", session, "-n", window, "-x", "200", "-y", "60",
                    "-P", "-F", "#{pane_id}", command).stdout.strip()
    elif first_in_window:
        pane = tmux("new-window", "-d", "-t", f"{session}:", "-n", window,
                    "-P", "-F", "#{pane_id}", command).stdout.strip()
    else:
        pane = tmux("split-window", "-h", "-t", target, "-P", "-F", "#{pane_id}",
                    command).stdout.strip()
    tmux("set-option", "-w", "-t", target, "pane-border-status", "top")
    tmux("set-option", "-w", "-t", target, "pane-border-format", " #{@stage} ")
    tmux("select-layout", "-t", target, "even-horizontal")
    attach_pane(pane, name, host)
    info(f"started {name}")
    return pane


def restart_pane(session, name, command, host):
    pane = pane_for(session, name)
    stop_pane(pane)
    tmux("respawn-pane", "-k", "-t", pane, command)
    attach_pane(pane, name, host)


def bring_up_robot_hardware(session, command, host):
    """Wait for the simulated arm controller in robot-hardware, recreating it if needed.

    sim_control.launch.py waits for /clock and /physics_sim/panda_umi/arm/joint_states
    before starting ros2_control_node, so retries only recreate robot-hardware and never
    restart the simulator.
    """
    info("waiting for robot-hardware arm controller")
    for attempt in range(1, ARM_ATTEMPTS + 1):
        if attempt > 1:
            info("recreating robot-hardware")
            restart_pane(session, ROBOT_HARDWARE_PANE, command, host)
        time.sleep(ARM_WAIT_S)
        deadline = time.time() + ARM_POLL_S
        while time.time() < deadline:
            state = controller_state(ARM_CONTROLLER)
            if state == "active":
                info(f"arm controller active in robot-hardware (attempt {attempt})")
                return
            if state != "unknown":
                activate_missing()
                if controller_state(ARM_CONTROLLER) == "active":
                    info(f"arm controller active in robot-hardware (attempt {attempt})")
                    return
            time.sleep(5)
        info(f"arm controller not active after attempt {attempt}")
    fail("the simulated arm controller did not activate in robot-hardware")


def reset_ros_cli():
    """Stop the ros2 CLI daemon, which caches the DDS settings it was started with."""
    subprocess.run(["bash", "-c", f"source {ROS_SETUP} && source {DDS_ENV} && "
                                  "timeout 30 ros2 daemon stop"], capture_output=True)


def verify(session_wait_s=240):
    """Wait until the perception and coordinator report ready, as the demo checks do.

    Each check polls on its own thread, so a slow check does not hold up the others.
    """
    reset_ros_cli()
    checks = {
        "esdf": lambda: "average rate" in shell(
            "timeout 25 ros2 topic hz /field/esdf --window 4", timeout=40),
        "tracks": lambda: "class_name" in shell(
            "timeout 60 ros2 topic echo /multiview_semantic_surflet_fusion/tracks --once",
            timeout=75),
        "coordinator": lambda: "ready" in shell(
            "timeout 20 ros2 param get /manipulation_coordinator status_message", timeout=30),
    }
    deadline = time.time() + session_wait_s

    def poll(check):
        while time.time() < deadline:
            if check():
                return True
            time.sleep(1)
        return False

    with ThreadPoolExecutor(max_workers=len(checks)) as pool:
        futures = {name: pool.submit(poll, check) for name, check in checks.items()}
        ready = {name: future.result() for name, future in futures.items()}
    for name, ok in ready.items():
        info(f"check {name}: {'ok' if ok else 'NOT READY'}")
    return all(ready.values())


def layout_for(args):
    """The window layout with the panes this host runs for the selected transports."""
    layout = []
    for window, panes in LAYOUT:
        kept = []
        for name, members in panes:
            if name == SIM_PANE and args.sim_host:
                continue
            if name == "vla-tui" and transport_of(args, "vla") == "image":
                # The VLA reads the raw camera topics; the compressors are not needed.
                members = [m for m in members if m not in ("camera-shm", "camera-wrist")]
            kept.append((name, members))
        layout.append((window, kept))
    return layout


def command_up(args):
    if session_exists(args.session):
        fail(f"tmux session {args.session} already runs the demo (use `down` first)")
    # The controller checks go through the ros2 CLI daemon, which keeps the DDS settings it
    # started with. A daemon from an earlier run reports every controller as unknown.
    reset_ros_cli()
    runtime = json.loads((args.site / "rendered" / "runtime.json").read_text())
    preflight(args, runtime)
    host = host_layout(args)
    wrappers = wrapper_bodies(runtime, path_map(args, host), host, args)
    commands = {}
    layout = layout_for(args)
    for _, panes in layout:
        for name, members in panes:
            if args.no_ui and name == UI_PANE:
                continue
            commands[name] = pane_command(members or [name], wrappers)
    session_created = False
    started = set()
    for window, panes in layout:
        first = True
        for name, _ in panes:
            if args.no_ui and name == UI_PANE:
                continue
            if session_created:
                dependent = PANE_NEEDS.get(name, set()) & started
                time.sleep(DEPENDENT_SETTLE_S if dependent else INDEPENDENT_SETTLE_S)
            start_pane(args.session, window, name, commands[name], host, first,
                       not session_created)
            session_created = True
            if name == ROBOT_HARDWARE_PANE:
                bring_up_robot_hardware(args.session, commands[name], host)
            started.add(name)
            first = False
    info(f"demo running in tmux session {args.session}: windows {', '.join(w for w, _ in LAYOUT)} "
         f"(attach: tmux attach -t {args.session})")
    if args.no_verify:
        return
    if not verify():
        fail("the demo did not report ready; see the panes and logs in " + str(host / "logs"))
    info("demo ready")


def command_down(args):
    if not session_exists(args.session):
        info("no demo session")
        return
    for pane in all_panes(args.session):
        stop_pane(pane)
    tmux("kill-session", "-t", args.session)
    reset_ros_cli()
    info("demo stopped")


def command_status(args):
    if not session_exists(args.session):
        info("no demo session")
        return
    panes = tmux("list-panes", "-s", "-t", args.session, "-F",
                 "#{window_name} #{@stage} dead=#{pane_dead}").stdout.splitlines()
    info("panes: " + "; ".join(panes))
    info(f"{ARM_CONTROLLER}: {controller_state(ARM_CONTROLLER)}")
    info(f"{BROADCASTER}: {controller_state(BROADCASTER)}")


def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("command", nargs="?", default="up", choices=["up", "down", "status"])
    parser.add_argument("--site", type=Path, default=Path.home() / "rpp-ws" / "site",
                        help="site directory with rendered/runtime.json, bundle/ and models/")
    parser.add_argument("--workspace", type=Path, default=Path.home() / "rpp-ws",
                        help="workspace with install/, .venv/ and rpp-dds.env")
    parser.add_argument("--session", default=SESSION_DEFAULT, help="tmux session name")
    parser.add_argument("--display", default=os.environ.get("DISPLAY") or ":0")
    parser.add_argument("--xauthority", default=None)
    parser.add_argument("--no-ui", action="store_true", help="leave out the operator panel")
    parser.add_argument("--no-verify", action="store_true", help="do not wait for the ready checks")
    parser.add_argument("--vla-model", type=Path, default=None,
                        help="OpenVINO model directory of the VLA runtime")
    parser.add_argument("--sim-host", action="store_true",
                        help="the simulator runs on another host: no local simulator pane, "
                             "camera nodes default to compressed transport")
    parser.add_argument("--transport", action="append", default=[], metavar="MODE|NODE=MODE",
                        help="camera transport across all nodes (shm, image, compressed) or a "
                             "per-node override NODE=MODE; nodes: " + ", ".join(TRANSPORT_NODES))
    parser.add_argument("--depth-compression", choices=DEPTH_COMPRESSION_MODES, default="none",
                        help="depth transport compression when --transport=compressed: none "
                             "(default, raw depth) or rvl (requires RVL on both ends)")
    parser.add_argument("--chunk-viewer", action="store_true",
                        help="draw the predicted VLA chunks with the executor's RViz markers "
                             "(a 250 Hz executor on the demo host; leave off for the tests)")
    parser.add_argument("--vla-engage", action="store_true",
                        help="let the VLA command the arm after start (default: dry-run)")
    parser.add_argument("--vla-task", default=VLA_TASK,
                        help="task text the VLA policy is prompted with")
    parser.add_argument("--vla-latency-log", default=None,
                        help="optional JSONL file path for per-chunk VLA inference latency logging")
    parser.add_argument("--scene", default=SCENE_DEFAULT,
                        help="simulation scene: a file of the site bundle's config/scene, or a "
                             "panda_umi_description scene name such as cube_pick_and_place")
    parser.add_argument("--semantic-device", default=None,
                        help="override semantic-perception OpenVINO device (e.g. GPU, NPU, CPU)")
    parser.add_argument("--semantic-model-size", default=None,
                        help="override semantic-perception model size (e.g. nano, large, xlarge)")
    parser.add_argument("--semantic-imgsz", type=int, default=None,
                        help="override semantic-perception input resolution (320, 640, or 1280)")
    args = parser.parse_args(argv)
    args.site = args.site.expanduser().resolve()
    args.workspace = args.workspace.expanduser().resolve()
    args.dds_env = args.workspace / "rpp-dds.env"
    if args.xauthority is None:
        gdm = Path(f"/run/user/{os.getuid()}/gdm/Xauthority")
        args.xauthority = str(gdm if gdm.exists() else Path.home() / ".Xauthority")
    return args


def main(argv=None):
    global WS, DDS_ENV, VLA_MODEL, CHUNK_VIEWER
    args = parse_args(argv)
    WS = args.workspace
    DDS_ENV = args.dds_env
    CHUNK_VIEWER = args.chunk_viewer
    if args.vla_model is not None:
        VLA_MODEL = args.vla_model.expanduser().resolve()
    args.transport = parse_transport(args.transport)
    handlers = {"up": command_up, "down": command_down, "status": command_status}
    handlers[args.command](args)
    return 0


WS = Path.home() / "rpp-ws"
DDS_ENV = WS / "rpp-dds.env"

if __name__ == "__main__":
    sys.exit(main())
