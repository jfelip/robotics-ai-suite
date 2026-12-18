#!/usr/bin/env python3
# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Run the live integration suite (tests/integration) against a fresh simulated stack.

The runner checks the host, brings the stack up, optionally opens RViz, runs pytest in
the rpp-dev image against the running stack, and always tears the stack down again.

Targets:
  split    the simulator runs here (scripts/rpp_sim_host.sh) and the stack on the demo
           host over SSH (scripts/rpp_host_demo.py --sim-host), as in the robot cell.
  compose  the rendered single-host Compose deployment of the site
           (deployment.operate.bringup). It has no VLA runtime, so the VLA test skips.

  scripts/rpp_integration_tests.py --target split --viewer --rviz -k peg
"""

import argparse
import datetime
import os
import shlex
import subprocess
import sys
import time
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from deployment.render.source_manifest import load_manifest, resolve_revision  # noqa: E402

SOURCES = ROOT / "deployment" / "runtime.sources.yaml"
SUITE = ROOT / "tests" / "integration"
CACHE = Path.home() / ".cache" / "rpp-integration"
SIM_HOST_STATE = Path.home() / ".cache" / "rpp-sim-host"
DEFAULT_SCENE = "pick_and_sort_scene.yaml"
DEFAULT_VLA_MODEL = os.environ.get("RPP_VLA_MODEL", "")
# A pytest run that stopped because its session went dirty exits with this code; keep it equal
# to RESTART_EXIT in tests/integration/conftest.py.
RESTART_EXIT = 75
MAX_RESTARTS = 10
RAN_RECORD = "ran.txt"
REMOTE_SESSION = "rpp-integration"
REMOTE_LOG = "~/rpp-integration-up.log"
DEMO_SESSION = "rpp-sim"
DEFAULT_RVIZ_CONFIG = SUITE / "rviz" / "integration.rviz"
RVIZ_IMAGE_CLASS = "rviz_default_plugins/Image"
RVIZ_COMPRESSED_SUFFIX = "/compressed"
RVIZ_RAW_IMAGE_SUFFIX = "/image_raw"
RVIZ_CONTAINER = "rpp-integration-rviz"
TEST_CONTAINER = "rpp-integration-tests"
INTERFACE_PACKAGES = ("physics_sim_interfaces", "physics_sim", "policy_execution_guardrails_msgs")
INTERFACE_SOURCES = ("physics", "control")
TRANSPORT_MODES = ("shm", "image", "compressed")
SIM_ENGINES = ("pybullet", "mujoco")
DEPTH_COMPRESSION_CHOICES = ("auto", "rvl", "none")
RVL_LIB_PATH = "/opt/ros/jazzy/lib/libcompressed_depth_image_transport.so"
RVL_PROBE_CMD = (
    f"python3 -c \"import pathlib, sys; p = pathlib.Path('{RVL_LIB_PATH}'); "
    "sys.exit(0 if p.is_file() and b'RvlCodec' in p.read_bytes() else 1)\""
)


def info(message):
    stamp = time.strftime("%H:%M:%S")
    print(f"[rpp-integration {stamp}] {message}", flush=True)


class RunnerError(RuntimeError):
    """A check or step failed; the message says what to do."""


def run(command, check=True, capture=False, timeout=None, cwd=ROOT):
    """Run a command; return the CompletedProcess."""
    result = subprocess.run(command, cwd=cwd, text=True, timeout=timeout,
                            capture_output=capture)
    if check and result.returncode != 0:
        detail = (result.stderr or result.stdout or "").strip()[-2000:] if capture else ""
        raise RunnerError(f"command failed ({result.returncode}): {shlex.join(command)}\n{detail}")
    return result


def ssh(args, command, check=True, timeout=60):
    """Run a shell command on the demo host."""
    return run(["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8",
                f"{args.ssh_user}@{args.peer}", command], check=check, capture=True,
               timeout=timeout)


# --- Preflight ---------------------------------------------------------------------------

def image_labels(image):
    result = run(["docker", "image", "inspect", "--format", "{{json .Config.Labels}}", image],
                 check=False, capture=True)
    if result.returncode != 0:
        raise RunnerError(f"image {image} is missing: build it (deployment.build.build_all)")
    return yaml.safe_load(result.stdout) or {}


def check_image_pins(images):
    """Every rpp.source label of the images equals its resolved pinned revision."""
    pins = {name: resolve_revision(spec["path"], spec["revision"])
            for name, spec in load_manifest(SOURCES).sources().items()}
    stale = []
    for image in images:
        for label, value in image_labels(image).items():
            name = label.removeprefix("rpp.source.")
            if label.startswith("rpp.source.") and name in pins and pins[name] != value:
                stale.append(f"{image} {name} {value[:8]} (pin {pins[name][:8]})")
    if stale:
        raise RunnerError("images built from other revisions than the pins: " + "; ".join(stale)
                          + ". Rebuild them: python3 -m deployment.build.build_all")


def check_bundle_scene(site):
    """The site bundle's scene is the pinned scene; a stale bundle hides scene changes."""
    bundle = site / "bundle" / "config" / "scene" / DEFAULT_SCENE
    spec = load_manifest(SOURCES).sources()["robot"]
    commit = resolve_revision(spec["path"], spec["revision"])
    git_path = (f"panda_umi_description/config/{DEFAULT_SCENE}" if spec["directory"] == "."
                else f"{spec['directory']}/panda_umi_description/config/{DEFAULT_SCENE}")
    pinned = run(["git", "-C", str(spec["path"]), "show", f"{commit}:./{git_path}"],
                 capture=True).stdout
    if not bundle.is_file() or bundle.read_text() != pinned:
        raise RunnerError(f"{bundle} differs from the pinned scene: re-seed the bundle "
                          "(python3 -m deployment.render.prepare_site --simulation) and copy "
                          "config/scene and sources.json into it")


def remote_host_demo_script(args):
    """Locate rpp_host_demo.py on Machine B (partial robotics-ai-suite clone or standalone)."""
    probe = (
        f"cd {args.remote_workspace} && "
        "for p in src/robotics-performance-primitives/scripts/rpp_host_demo.py "
        "src/scripts/rpp_host_demo.py; do "
        "[ -f \"$p\" ] && printf '%s\\n' \"$p\" && exit 0; done; exit 1"
    )
    result = ssh(args, probe, check=False)
    if result.returncode == 0 and result.stdout.strip():
        return result.stdout.strip().splitlines()[0]
    return "src/robotics-performance-primitives/scripts/rpp_host_demo.py"


def check_demo_host(args):
    """The demo host is reachable, idle, and runs this workspace commit."""
    if ssh(args, "true", check=False).returncode != 0:
        raise RunnerError(f"cannot reach {args.ssh_user}@{args.peer} with key-based SSH")
    local = run(["git", "rev-parse", "HEAD"], capture=True).stdout.strip()
    remote = ssh(args, f"git -C {args.remote_workspace}/src rev-parse HEAD").stdout.strip()
    if remote != local and not args.allow_host_mismatch:
        raise RunnerError(f"the demo host runs workspace {remote[:8]}, this checkout is "
                          f"{local[:8]}: update {args.remote_workspace}/src and rebuild, or "
                          "pass --allow-host-mismatch")
    sessions = ssh(args, "tmux ls 2>/dev/null || true").stdout
    busy = [s for s in (DEMO_SESSION, REMOTE_SESSION, "rpp-split") if f"{s}:" in sessions]
    if busy and not args.attach:
        raise RunnerError(f"the demo host already runs {busy}: stop it first, or pass --attach")


def check_local_idle(args):
    names = run(["docker", "ps", "--format", "{{.Names}}"], capture=True).stdout.split()
    busy = [n for n in names if n.startswith(("rpp-sim-host", "rpp-integration", args.project))]
    if busy and not args.attach:
        raise RunnerError(f"containers already running: {busy}: stop them, or pass --attach")


def rvl_supported_in_image(image):
    """Return True if the image's compressed_depth_image_transport includes RvlCodec."""
    result = run(["docker", "run", "--rm", "--entrypoint", "bash", image, "-c", RVL_PROBE_CMD],
                 check=False, capture=True)
    return result.returncode == 0


def rvl_supported_on_host(args):
    """Return True if the demo host's compressed_depth_image_transport includes RvlCodec."""
    return ssh(args, RVL_PROBE_CMD, check=False, timeout=20).returncode == 0


def resolve_depth_compression(args):
    """Decide whether depth uses RVL compression or stays uncompressed."""
    if args.transport != "compressed":
        if args.depth_compression == "rvl":
            raise RunnerError("--depth-compression rvl requires --transport compressed")
        args.resolved_depth_compression = "none"
        return
    if args.depth_compression == "none":
        args.resolved_depth_compression = "none"
        info("depth compression: none (raw depth requested)")
        return
    sim_rvl = rvl_supported_in_image("rpp-simulation:0.1.0")
    peer_rvl = (rvl_supported_on_host(args) if args.target == "split"
                else rvl_supported_in_image("rpp-perception:0.1.0"))
    if sim_rvl and peer_rvl:
        args.resolved_depth_compression = "rvl"
        info("depth compression: rvl (RVL codec verified on both ends)")
    elif args.depth_compression == "rvl":
        raise RunnerError(
            f"--depth-compression rvl requested, but RvlCodec is unavailable "
            f"(sim={sim_rvl}, peer={peer_rvl})"
        )
    else:
        args.resolved_depth_compression = "none"
        info(f"depth compression: none (RVL unavailable on both ends: "
             f"sim={sim_rvl}, peer={peer_rvl})")


def preflight(args):
    info("preflight")
    images = ["rpp-dev:0.1.0"]
    if args.target == "split":
        images.append("rpp-simulation:0.1.0")
    if args.rviz:
        images.append("rpp-ui:0.1.0")
    for image in images:
        image_labels(image)
    check_image_pins([i for i in images if i != "rpp-dev:0.1.0"])
    check_bundle_scene(args.site)
    if (args.viewer or args.rviz) and not os.environ.get("DISPLAY"):
        raise RunnerError("--viewer and --rviz need DISPLAY (this desktop's X server)")
    if args.rviz and not args.rviz_config.is_file():
        raise RunnerError(f"RViz config not found: {args.rviz_config}")
    check_local_idle(args)
    if args.target == "split":
        check_demo_host(args)
    elif args.scene != DEFAULT_SCENE or args.viewer or args.sim_engine:
        raise RunnerError("the compose target runs the scene, viewer, and sim_engine of its "
                          "site.yaml (sim-scene launch_arguments); set them there and re-render")
    resolve_depth_compression(args)


# --- Message interfaces for the test process ---------------------------------------------

def interfaces(args):
    """Build the interface packages rpp-dev lacks into a cache keyed by their pins."""
    sources = load_manifest(SOURCES).sources()
    key = "-".join(resolve_revision(sources[name]["path"], sources[name]["revision"])[:10]
                   for name in INTERFACE_SOURCES)
    target = CACHE / "interfaces" / key
    if (target / "install" / "setup.bash").is_file():
        return target
    info(f"building {', '.join(INTERFACE_PACKAGES)} into {target}")
    target.mkdir(parents=True, exist_ok=True)
    paths = " ".join(f"/src/{sources[name]['directory']}" for name in INTERFACE_SOURCES)
    script = (f"source /opt/ros/jazzy/setup.bash && cd /work && colcon --log-base /work/log build "
              f"--base-paths {paths} --build-base /work/build --install-base /work/install "
              f"--packages-up-to {' '.join(INTERFACE_PACKAGES)} "
              "--cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release")
    run(["docker", "run", "--rm", "--user", f"{os.getuid()}:{os.getgid()}",
         "-v", f"{ROOT}:/src:ro", "-v", f"{target}:/work", "--entrypoint", "bash",
         "rpp-dev:0.1.0", "-c", script])
    return target


# --- Bring-up and teardown -------------------------------------------------------------

def scene_name(args):
    return args.scene if args.scene.endswith(".yaml") else f"{args.scene}_scene.yaml"


def wait_remote_ready(args):
    deadline = time.monotonic() + args.ready_timeout
    while time.monotonic() < deadline:
        tail = ssh(args, f"tail -3 {REMOTE_LOG} 2>/dev/null || true", check=False).stdout
        if "demo ready" in tail:
            return
        if "did not report ready" in tail or "Traceback" in tail or "error:" in tail.lower():
            raise RunnerError(f"the demo host did not come up:\n{tail}")
        time.sleep(3)
    raise RunnerError(f"the demo host was not ready within {args.ready_timeout} s")


def bring_up_split(args):
    compress_depth = "true" if args.resolved_depth_compression == "rvl" else "false"
    sim = [str(ROOT / "scripts" / "rpp_sim_host.sh"), "--peer", args.peer,
           "--interface", args.interface, "--domain", str(args.domain), "--site", str(args.site),
           "--scene", scene_name(args), "--transport", args.transport,
           "--compress-depth", compress_depth]
    if args.sim_engine:
        sim.extend(["--sim-engine", args.sim_engine])
    if args.viewer:
        sim.append("--viewer")
    engine_note = f", sim_engine={args.sim_engine}" if args.sim_engine else ""
    info(f"starting the simulator here (transport={args.transport}, "
         f"depth_compression={args.resolved_depth_compression}{engine_note})")
    run(sim)
    demo_script = remote_host_demo_script(args)
    remote_site = f"{args.remote_workspace.rstrip('/')}/site"
    demo = ["python3", demo_script, "up", "--sim-host", "--vla-engage",
            "--workspace", args.remote_workspace, "--site", remote_site,
            "--vla-model", args.vla_model, "--vla-task", args.vla_task,
            "--scene", scene_name(args), "--transport", args.transport,
            "--depth-compression", args.resolved_depth_compression]
    command = (f"cd {args.remote_workspace} && tmux new-session -d -s {REMOTE_SESSION} "
               + shlex.quote(f"{shlex.join(demo)} 2>&1 | tee {REMOTE_LOG}; sleep infinity"))
    info(f"starting the stack on {args.peer}")
    ssh(args, command)
    wait_remote_ready(args)


def compose_file(args):
    return args.site / "rendered" / "compose.yaml"


def bring_up_compose(args):
    info("starting the Compose deployment")
    run([sys.executable, "-m", "deployment.operate.bringup", "--compose", str(compose_file(args)),
         "--execute", "--confirm-exclusive-ownership"])


def tear_down(args):
    """Stop RViz, the stack and the simulator; report what is still running."""
    info("tearing down")
    run(["docker", "rm", "-f", RVIZ_CONTAINER, TEST_CONTAINER], check=False, capture=True)
    if args.target == "split":
        demo_script = remote_host_demo_script(args)
        ssh(args, f"cd {args.remote_workspace} && timeout 240 python3 {shlex.quote(demo_script)}"
                  f" down --workspace {shlex.quote(args.remote_workspace)};"
                  f" tmux kill-session -t {REMOTE_SESSION} 2>/dev/null; true",
            check=False, timeout=300)
        run([str(ROOT / "scripts" / "rpp_sim_host.sh"), "--stop", "--site", str(args.site)],
            check=False, capture=True)
    else:
        run(["docker", "compose", "-f", str(compose_file(args)), "down"], check=False,
            capture=True)
    left = [n for n in run(["docker", "ps", "--format", "{{.Names}}"], capture=True).stdout.split()
            if n.startswith(("rpp-sim-host", "rpp-integration", args.project))]
    if args.target == "split":
        sessions = ssh(args, "tmux ls 2>/dev/null || true", check=False).stdout
        left += [f"{args.peer}:{s}" for s in (DEMO_SESSION, REMOTE_SESSION) if f"{s}:" in sessions]
    if left:
        info(f"WARNING still running after teardown: {left}")
    else:
        info("both hosts are clean")


# --- RViz and pytest ------------------------------------------------------------------

def dds(args):
    """(profile path, domain, discovery range) the test containers use."""
    if args.target == "split":
        return SIM_HOST_STATE / "cyclonedds.xml", args.domain, "SUBNET"
    runtime = yaml.safe_load((args.site / "rendered" / "runtime.json").read_text())
    environment = runtime.get("environment", {})
    return (args.site / "dds.xml", int(environment.get("ROS_DOMAIN_ID", 0)),
            environment.get("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST"))


def ros_container(args, name, image, report_dir, extra=()):
    profile, domain, discovery = dds(args)
    command = ["docker", "run", "--name", name, "--network", "host", "--ipc", "host",
               "--user", f"{os.getuid()}:{os.getgid()}",
               "-v", f"{ROOT}:/ws:ro", "-v", f"{report_dir}:/results",
               "-v", f"{profile}:/etc/rpp/dds.xml:ro",
               "-e", f"ROS_DOMAIN_ID={domain}", "-e", "RMW_IMPLEMENTATION=rmw_cyclonedds_cpp",
               "-e", "CYCLONEDDS_URI=file:///etc/rpp/dds.xml",
               "-e", f"ROS_AUTOMATIC_DISCOVERY_RANGE={discovery}",
               "-e", "PYTHONDONTWRITEBYTECODE=1", "-e", "HOME=/tmp", "-e", "ROS_LOG_DIR=/tmp/ros"]
    return command + list(extra) + ["--entrypoint", "bash", image]


def _rewrite_image_displays(displays: list[dict], transport: str) -> None:
    """Rewrite RViz Image display topics for the active camera transport."""
    for display in displays:
        if not isinstance(display, dict):
            continue
        nested = display.get("Displays")
        if isinstance(nested, list):
            _rewrite_image_displays(nested, transport)
        if display.get("Class") != RVIZ_IMAGE_CLASS:
            continue
        topic = display.get("Topic")
        if not isinstance(topic, dict):
            continue
        value = topic.get("Value")
        if not isinstance(value, str):
            continue
        base = value.removesuffix(RVIZ_COMPRESSED_SUFFIX)
        if transport == "compressed" and base.endswith(RVIZ_RAW_IMAGE_SUFFIX):
            topic["Value"] = f"{base}{RVIZ_COMPRESSED_SUFFIX}"
        else:
            topic["Value"] = base
        topic.pop("Transport Hint", None)
        display.pop("Transport Hint", None)


def render_rviz_config(source: Path, transport: str, dest: Path) -> Path:
    """Render an RViz config with image topics matching the pipeline transport.

    In ROS 2 Jazzy, ``rviz_default_plugins/Image`` derives the image_transport
    plugin from ``Topic.Value`` (for example ``.../image_raw/compressed``).
    """
    config = yaml.safe_load(source.read_text(encoding="utf-8"))
    displays = config.get("Visualization Manager", {}).get("Displays", [])
    if isinstance(displays, list):
        _rewrite_image_displays(displays, transport)
    dest.parent.mkdir(parents=True, exist_ok=True)
    dest.write_text(yaml.safe_dump(config, sort_keys=False), encoding="utf-8")
    return dest


def start_rviz(args, report_dir):
    rendered = render_rviz_config(args.rviz_config, args.transport, report_dir / "integration.rviz")
    display = ["-e", f"DISPLAY={os.environ['DISPLAY']}", "-v", "/tmp/.X11-unix:/tmp/.X11-unix",
               "-e", "XAUTHORITY=/run/rpp/xauthority",
               "-v", f"{os.environ.get('XAUTHORITY', Path.home() / '.Xauthority')}"
                     ":/run/rpp/xauthority:ro"]
    command = ros_container(args, RVIZ_CONTAINER, "rpp-ui:0.1.0", report_dir, display)
    command[2:2] = ["-d"]
    script = ("source /opt/ros/jazzy/setup.bash && source /opt/rpp/setup.bash 2>/dev/null; "
              f"exec rviz2 -d /results/{shlex.quote(rendered.name)}")
    run(command + ["-c", script], capture=True)
    info("RViz opened")


def pytest_command(args, attempt=0, nodeids=None, collect=False):
    """The pytest command of one run: the suite, or only the listed tests."""
    # The suite options use the --name=value form: pytest's first argument
    # pass does not know them yet and would take a separate value for a path.
    junit = "junit.xml" if attempt == 0 else f"junit-{attempt}.xml"
    pytest = ["python3", "-m", "pytest"]
    pytest += nodeids if nodeids else ["/ws/tests/integration"]
    pytest += ["--live", "-p", "no:cacheprovider", "--report-dir=/results",
               f"--target={args.target}", f"--camera-transport={args.transport}"]
    if collect:
        pytest += ["--collect-only", "-q"]
    else:
        pytest += [f"--junitxml=/results/{junit}", "-rA"]
    if args.vla_attempts is not None:
        pytest += [f"--vla-attempts={args.vla_attempts}"]
    if args.k:
        pytest += ["-k", args.k]
    if args.m:
        pytest += ["-m", args.m]
    return pytest + args.pytest_args


def pytest_in_container(args, report_dir, interface_dir, pytest, capture=False):
    """Run a pytest command in the rpp-dev image, against the running stack."""
    script = ("source /opt/ros/jazzy/setup.bash && source /opt/rpp/setup.bash 2>/dev/null; "
              "source /interfaces/install/setup.bash && cd /ws/tests/integration && "
              + shlex.join(pytest))
    command = ros_container(args, TEST_CONTAINER, "rpp-dev:0.1.0", report_dir,
                            ["-v", f"{interface_dir}:/interfaces:ro"])
    command[2:2] = ["--rm"]
    return run(command + ["-c", script], check=False, capture=capture)


def run_pytest(args, report_dir, interface_dir, attempt=0, nodeids=None):
    pytest = pytest_command(args, attempt, nodeids)
    info("running pytest: " + shlex.join(pytest))
    return pytest_in_container(args, report_dir, interface_dir, pytest).returncode


def collect_nodeids(args, report_dir, interface_dir):
    """The node ids of the selection, in collection order."""
    result = pytest_in_container(args, report_dir, interface_dir,
                                 pytest_command(args, collect=True), capture=True)
    return [line.strip() for line in result.stdout.splitlines()
            if "::" in line and line.split("::")[0].endswith(".py") and not line.startswith(" ")]


def ran_nodeids(report_dir):
    ran = report_dir / RAN_RECORD
    return set(ran.read_text(encoding="utf-8").split()) if ran.exists() else set()


def bring_up(args):
    (bring_up_split if args.target == "split" else bring_up_compose)(args)


def run_suite(args, report_dir, interface_dir):
    """Run the selection. A dirty session stops a run; the stack is then restarted and the
    tests that have not run yet continue on it.
    """
    (report_dir / RAN_RECORD).unlink(missing_ok=True)
    code = run_pytest(args, report_dir, interface_dir)
    restarts = 0
    while code == RESTART_EXIT:
        if args.attach:
            info("the session went dirty on a stack that is not ours to restart (--attach)")
            return code
        restarts += 1
        if restarts > MAX_RESTARTS:
            info(f"the session went dirty {restarts} times; stopping")
            return 1
        remaining = [n for n in collect_nodeids(args, report_dir, interface_dir)
                     if n not in ran_nodeids(report_dir)]
        if not remaining:
            return 0
        info(f"session dirty: restarting the stack ({restarts}), {len(remaining)} tests left")
        tear_down(args)
        bring_up(args)
        if args.rviz:
            start_rviz(args, report_dir)
        code = run_pytest(args, report_dir, interface_dir, attempt=restarts, nodeids=remaining)
    return code


# --- Main ------------------------------------------------------------------------------

def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0],
                                     formatter_class=argparse.RawDescriptionHelpFormatter,
                                     epilog="\n".join(__doc__.splitlines()[5:]))
    parser.add_argument("--target", choices=("split", "compose"), default="split")
    parser.add_argument("--transport", choices=TRANSPORT_MODES, default=None,
                        help="camera transport for the pipeline (default: compressed for split, "
                             "shm for compose)")
    parser.add_argument("--depth-compression", choices=DEPTH_COMPRESSION_CHOICES, default=None,
                        help="depth compression in compressed mode: auto (RVL if both ends "
                             "support it, else raw), rvl, or none (default: auto for compressed, "
                             "none otherwise)")
    parser.add_argument("--peer", default=os.environ.get("RPP_DEMO_HOST", ""),
                        help="demo host address (split; or set RPP_DEMO_HOST)")
    parser.add_argument("--ssh-user",
                        default=os.environ.get("RPP_SSH_USER") or os.environ.get("USER", ""),
                        help="SSH user on the demo host (default: RPP_SSH_USER or $USER)")
    parser.add_argument("--interface", default="enp45s0", help="DDS interface here (split)")
    parser.add_argument("--domain", type=int, default=47, help="ROS domain (split)")
    parser.add_argument("--remote-workspace", default="~/rpp-ws",
                        help="workspace on the demo host (src/ is this repository)")
    parser.add_argument("--site", type=Path, default=ROOT / "sites" / "sim-manipulation")
    parser.add_argument("--viewer", action="store_true", help="open the physics viewer")
    parser.add_argument("--rviz", action="store_true", help="open RViz with the test layout")
    parser.add_argument("--rviz-config", type=Path, default=DEFAULT_RVIZ_CONFIG,
                        help="RViz config file used with --rviz")
    parser.add_argument("--scene", default=DEFAULT_SCENE, help="simulation scene")
    parser.add_argument("--sim-engine", choices=SIM_ENGINES, default=None,
                        help="physics engine backend override (split target; default: site/pybullet)")
    parser.add_argument("--vla-model", default=DEFAULT_VLA_MODEL,
                        help="VLA model directory on the demo host (required for split bring-up; "
                             "or set RPP_VLA_MODEL)")
    parser.add_argument("--vla-task", default=None,
                        help="VLA task (default: vla.task of tests/integration/config)")
    parser.add_argument("--vla-attempts", type=int, default=None)
    parser.add_argument("-k", default=None, help="pytest -k expression")
    parser.add_argument("-m", default=None, help="pytest -m expression")
    parser.add_argument("--report-dir", type=Path, default=None)
    parser.add_argument("--ready-timeout", type=float, default=900.0)
    parser.add_argument("--attach", action="store_true",
                        help="use the stack that is already up; no bring-up or teardown")
    parser.add_argument("--keep-up", action="store_true", help="leave the stack up afterwards")
    parser.add_argument("--down", action="store_true",
                        help="only tear down a stack left up by --keep-up")
    parser.add_argument("--allow-host-mismatch", action="store_true",
                        help="run even if the demo host runs another workspace commit")
    parser.add_argument("pytest_args", nargs="*", help="extra pytest arguments, after --")
    args = parser.parse_args(argv)
    args.site = args.site.resolve()
    args.rviz_config = args.rviz_config.resolve()
    args.project = "rpp-sim-manipulation"
    if args.transport is None:
        args.transport = "compressed" if args.target == "split" else "shm"
    if args.depth_compression is None:
        args.depth_compression = "auto" if args.transport == "compressed" else "none"
    args.resolved_depth_compression = "none"
    if args.vla_task is None:
        scenarios = yaml.safe_load((SUITE / "config" / "scenarios.yaml").read_text())
        args.vla_task = scenarios["vla"]["task"]
    stamp = datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    args.report_dir = (args.report_dir
                       or ROOT / "log" / "integration" / f"{stamp}-{args.target}").resolve()
    return args


def main(argv=None):
    args = parse_args(argv)
    if args.target == "split":
        if not args.peer:
            print("error: --peer (or RPP_DEMO_HOST) is required for --target split",
                  file=sys.stderr)
            return 2
        if not args.ssh_user:
            print("error: --ssh-user (or RPP_SSH_USER / USER) is required for --target split",
                  file=sys.stderr)
            return 2
        if not args.attach and not args.down and not args.vla_model:
            print("error: --vla-model (or RPP_VLA_MODEL) is required for --target split bring-up",
                  file=sys.stderr)
            return 2
    if args.down:
        tear_down(args)
        return 0
    args.report_dir.mkdir(parents=True, exist_ok=True)
    started = False
    code = 2
    try:
        preflight(args)
        interface_dir = interfaces(args)
        if not args.attach:
            started = True
            bring_up(args)
        if args.rviz:
            start_rviz(args, args.report_dir)
        code = run_suite(args, args.report_dir, interface_dir)
    except (RunnerError, subprocess.TimeoutExpired) as error:
        info(f"ERROR {error}")
    except KeyboardInterrupt:
        info("interrupted")
    finally:
        if started and not args.keep_up:
            tear_down(args)
        elif args.rviz:
            run(["docker", "rm", "-f", RVIZ_CONTAINER], check=False, capture=True)
    info(f"report: {args.report_dir} (exit {code})")
    return code


if __name__ == "__main__":
    sys.exit(main())
