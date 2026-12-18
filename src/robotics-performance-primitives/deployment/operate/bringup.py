# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Start an approved rendered Compose deployment in explicit stages; preview by default."""

import argparse
import json
from pathlib import Path
import subprocess
import sys
import time

from deployment.render.camera_config import ConfigurationError, load_mapping
from deployment.render.compose import SERVICES, SIMULATED_SERVICES
from deployment.operate.preflight import check_host


STAGES = (
    ("0 simulated scene (replaces capture)", ("sim-scene",)),
    ("1 capture", ("camera-capture",)),
    ("2 control hardware", ("robot-hardware",)),
    ("2a policy cameras after robot TF", ("policy-cameras",)),
    ("2b environment collider feed", ("env-colliders",)),
    ("3 calibration", ("online-calibration",)),
    ("4 perception", ("scene-geometry", "semantic-perception")),
    ("5 UI", ("operator-ui",)),
    ("6a constraint control after geometry", ("constraint-control",)),
    ("6b orchestration backends", ("action-executor", "mode-manager")),
    ("6c manipulation", ("manipulation",)),
    ("7 Pi0.5 policy", ("pi05-policy",)),
)
# Started by hand for looking at the robot; bring-up never starts them.
OPT_IN = {"robot-viewer"}
# Runs once after robot-hardware and exits; `up --wait` would fail on it, so it is not staged.
ONE_SHOT = {"fr3-controllers"}
ARM_CONTROLLER = "arm_forward_velocity_controller"
ACTIVATION_ATTEMPTS = 3
# sim_control.launch.py waits for /clock and /physics_sim/panda_umi/arm/joint_states
# before starting ros2_control_node, then spawns controllers immediately. A short initial
# window lets the initial spawner switch complete before polling controller_manager.
ACTIVATION_WINDOW_S = 15.0
SPAWN_WAIT_S = 120.0
POLL_INTERVAL_S = 10.0
LIST_CONTROLLERS_TIMEOUT_S = 25
# Piped into the robot-hardware container, which has no deployment package.
BACKGROUND_THREADS = Path(__file__).with_name("background_threads.py")

INACTIVE_SETUP = (
    "import json, os, sys; "
    "config = json.load(open('/etc/rpp/runtime.json')); "
    "os.environ.update(config['environment']); "
    "os.execvp('ros2', ['ros2', 'run', 'controller_manager', 'spawner', sys.argv[1], "
    "'--inactive', '--controller-manager', sys.argv[2], "
    "'--controller-manager-timeout', '30', '--service-call-timeout', '10'])"
)


def startup_stages(compose: dict) -> list[tuple[str, list[str]]]:
    """Validate dependency ordering and the staged start of the selected services."""
    services = compose.get("services")
    if not isinstance(services, dict) or not services or services.keys() - SERVICES.keys() - SIMULATED_SERVICES.keys():
        raise ConfigurationError("Expected known services from deployment.render.compose")
    simulated = compose.get("x-rpp-hardware") == "simulated"
    if "robot-hardware" in services and not simulated:
        controller = services["robot-hardware"].get("x-rpp-inactive-controller")
        if not isinstance(controller, dict) or set(controller) != {"name", "manager"}:
            raise ConfigurationError("Regenerate Compose: inactive control-provider setup is required")
        if any(not isinstance(value, str) or not value or value.startswith("-")
               for value in controller.values()):
            raise ConfigurationError("Invalid inactive controller name or manager")
    selected = set(services) - OPT_IN - ONE_SHOT
    result = []
    started = set()
    for title, names in STAGES:
        current = [name for name in names if name in selected]
        if not current:
            continue
        for name in current:
            dependencies = services[name].get("depends_on", {})
            if not isinstance(dependencies, (dict, list)):
                raise ConfigurationError(f"{name}: malformed depends_on")
            missing = set(dependencies) - started
            if missing:
                raise ConfigurationError(
                    f"{name} has later or missing dependencies {sorted(missing)}; "
                    "regenerate Compose with the current deployment tools"
                )
        result.append((title, current))
        started.update(current)
    if started != selected:
        raise ConfigurationError("Startup schedule does not cover selected services")
    return result


def controller_is_active(listing: str, name: str) -> bool:
    """Return whether ``ros2 control list_controllers`` output lists ``name`` as active."""
    return any(line.split()[:1] == [name] and "active" in line.split()
               for line in listing.splitlines())


def arm_controller_active(base: list[str], environment: dict, manager: str) -> bool:
    """Return whether the simulated arm controller is active in robot-hardware.

    A query that does not answer counts as not active yet: the controller manager is busy
    while it spawns, and the caller polls again or recreates robot-hardware.
    """
    setup = "; ".join(f"export {key}={value}" for key, value in environment.items())
    try:
        result = subprocess.run(
            [*base, "exec", "-T", "robot-hardware", "bash", "-lc",
             f"source /opt/ros/jazzy/setup.bash && source /opt/rpp/setup.bash && {setup} && "
             f"timeout {LIST_CONTROLLERS_TIMEOUT_S} ros2 control list_controllers -c {manager}"],
            capture_output=True, text=True, timeout=LIST_CONTROLLERS_TIMEOUT_S + 20,
        )
    except subprocess.TimeoutExpired:
        return False
    return controller_is_active(result.stdout, ARM_CONTROLLER)


def ensure_simulated_arm(base: list[str], environment: dict, manager: str, timeout: int) -> None:
    """Recreate robot-hardware until the simulated arm controller activates.

    sim_control.launch.py waits for /clock and simulator joint states before starting
    ros2_control_node, so retries only recreate robot-hardware and leave sim-scene running.
    """
    time.sleep(ACTIVATION_WINDOW_S)
    for attempt in range(1, ACTIVATION_ATTEMPTS + 1):
        deadline = time.monotonic() + SPAWN_WAIT_S
        while time.monotonic() < deadline:
            if arm_controller_active(base, environment, manager):
                return
            time.sleep(POLL_INTERVAL_S)
        print(f"Arm controller not active after {SPAWN_WAIT_S:.0f} s (attempt {attempt}); "
              "recreating robot-hardware", flush=True)
        subprocess.run(
            [*base, "up", "-d", "--no-deps", "--force-recreate", "--wait",
             "--wait-timeout", str(timeout), "robot-hardware"],
            check=True, timeout=timeout + 30,
        )
        time.sleep(ACTIVATION_WINDOW_S)
    if not arm_controller_active(base, environment, manager):
        raise ConfigurationError(f"{ARM_CONTROLLER} did not activate after {ACTIVATION_ATTEMPTS} attempts")


def other_running_projects(project: str) -> set[str]:
    """Compose projects other than `project` that have running containers on this host."""
    result = subprocess.run(
        ["docker", "ps", "--format", '{{.Label "com.docker.compose.project"}}'],
        capture_output=True, text=True, timeout=30, check=False,
    )
    if result.returncode != 0:
        raise ConfigurationError("Could not list running containers: " + result.stderr.strip())
    return {line.strip() for line in result.stdout.splitlines() if line.strip()} - {project}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--compose", type=Path, required=True)
    parser.add_argument("--execute", action="store_true", help="Run preflight and start the staged services")
    parser.add_argument("--confirm-exclusive-ownership", action="store_true",
                        help="Operator confirms old owners are stopped and the robot is disarmed")
    parser.add_argument("--stage-timeout", type=int, default=120)
    args = parser.parse_args(argv)
    try:
        if args.stage_timeout <= 0:
            raise ConfigurationError("--stage-timeout must be positive")
        compose = load_mapping(args.compose)
        stages = startup_stages(compose)
        simulated = compose.get("x-rpp-hardware") == "simulated"
        for title, names in stages:
            print(f"{title}: {', '.join(names)}", flush=True)
            if "robot-hardware" in names and not simulated:
                print("  then load/configure arm controller inactive (no motion activation)", flush=True)
                print("  then demote background threads from the control-loop priority", flush=True)
        if not args.execute:
            print("Preview only. No processes started.")
            return 0
        if not args.confirm_exclusive_ownership:
            raise ConfigurationError("--execute requires --confirm-exclusive-ownership")
        others = other_running_projects(compose["name"])
        if others:
            raise ConfigurationError(
                "Other RPP sites are running on this host: " + ", ".join(sorted(others))
                + ". Stop them first; sites share hardware and cannot run together.")
        selected = {name for _, names in stages for name in names}
        scoped = {**compose, "services": {name: compose["services"][name] for name in selected}}
        errors = check_host(scoped)
        if errors:
            raise ConfigurationError("Preflight rejected bringup:\n" + "\n".join(errors))
        base = ["docker", "compose", "-f", str(args.compose.resolve())]
        subprocess.run([*base, "config", "--quiet"], check=True, timeout=30)
        for title, names in stages:
            print(f"Starting {title}; checking container running/health state only", flush=True)
            subprocess.run(
                [*base, "up", "-d", "--no-deps", "--no-build", "--pull", "never",
                 "--wait", "--wait-timeout", str(args.stage_timeout), *names],
                check=True, timeout=args.stage_timeout + 30,
            )
            if "robot-hardware" in names:
                if simulated:
                    runtime = json.loads(
                        (args.compose.resolve().parent / "runtime.json").read_text())
                    ensure_simulated_arm(
                        base, runtime["environment"], "/panda_umi/controller_manager",
                        args.stage_timeout)
                else:
                    controller = compose["services"]["robot-hardware"]["x-rpp-inactive-controller"]
                    print("Loading/configuring arm controller inactive; no activation requested", flush=True)
                    subprocess.run(
                        [*base, "exec", "-T", "robot-hardware", "bash", "-lc",
                         'source /opt/ros/jazzy/setup.bash && source /opt/rpp/setup.bash && '
                         'exec python3 -c "$1" "$2" "$3"',
                         "--", INACTIVE_SETUP, controller["name"], controller["manager"]],
                        check=True, timeout=args.stage_timeout,
                    )
                    if "fr3-controllers" in compose["services"]:
                        print("Loading the FR3 impedance controller inactive; no activation requested", flush=True)
                        subprocess.run(
                            [*base, "--profile", "fr3-spawn", "run", "--rm", "--no-deps", "fr3-controllers"],
                            check=True, timeout=args.stage_timeout,
                        )
                    print("Demoting controller-manager background threads from the "
                          "control-loop priority", flush=True)
                    subprocess.run(
                        [*base, "exec", "-T", "robot-hardware", "python3", "-"],
                        input=BACKGROUND_THREADS.read_text(), text=True,
                        check=True, timeout=args.stage_timeout,
                    )
        print("Staged startup complete. Verify ROS freshness/calibration/model readiness before motion.")
        return 0
    except (ConfigurationError, OSError, ValueError, subprocess.SubprocessError) as error:
        print(f"Bringup stopped: {error}\nNo further stages will start. "
              "Already-started services are left for operator inspection; no automatic stop/restart.",
              file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
