# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Restart the control/orchestration chain in dependency order; preview by default.

Clients of the controller manager keep stale handles after robot-hardware restarts,
which leaves mode transitions stuck in fault. This recreates them in bringup order.
"""

import argparse
from pathlib import Path
import subprocess
import sys

from deployment.operate.bringup import INACTIVE_SETUP, startup_stages
from deployment.render.camera_config import ConfigurationError, load_mapping


CHAIN = ("constraint-control", "action-executor", "mode-manager", "manipulation")
HARDWARE = "robot-hardware"

CONTROLLER_QUERY = (
    "import json, os, sys; "
    "config = json.load(open('/etc/rpp/runtime.json')); "
    "os.environ.update(config['environment']); "
    "os.execvp('ros2', ['ros2', 'control', 'list_controllers', '-c', sys.argv[1]])"
)


def recovery_order(compose: dict, include_hardware: bool) -> list[str]:
    """Return the rendered services to recreate, in validated bringup order."""
    order = [name for _, names in startup_stages(compose) for name in names]
    wanted = set(CHAIN) | ({HARDWARE} if include_hardware else set())
    if include_hardware and HARDWARE not in order:
        raise ConfigurationError("robot-hardware is not part of this rendered deployment")
    return [name for name in order if name in wanted]


def controller_is_active(output: str, controller: str) -> bool:
    for line in output.splitlines():
        fields = line.split()
        if fields and fields[0] == controller:
            return "active" in fields[2:]
    return False


def _compose(path: Path) -> list[str]:
    return ["docker", "compose", "-f", str(path.resolve())]


def _shell(base: list[str], service: str, script: str, *args: str, timeout: int):
    return subprocess.run(
        [*base, "exec", "-T", service, "bash", "-lc",
         'source /opt/ros/jazzy/setup.bash && source /opt/rpp/setup.bash && '
         'exec python3 -c "$1" "${@:2}"', "--", script, *args],
        capture_output=True, text=True, timeout=timeout,
    )


def check_arm_controller_inactive(base: list[str], controller: dict, timeout: int) -> None:
    """Refuse to restart hardware under an active motion controller (latches a Franka reflex)."""
    result = _shell(base, HARDWARE, CONTROLLER_QUERY, controller["manager"], timeout=timeout)
    if result.returncode != 0:
        raise ConfigurationError(
            "Cannot query the controller manager; confirm the arm is stopped and rerun with "
            "--hardware-unresponsive\n" + (result.stderr or result.stdout).strip()
        )
    if controller_is_active(result.stdout, controller["name"]):
        raise ConfigurationError(
            f"{controller['name']} is active. Stop the current mode (or switch to an idle mode) "
            "before restarting robot-hardware; restarting under an active controller latches "
            "a communication_constraints_violation reflex."
        )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--compose", type=Path, required=True)
    parser.add_argument("--include-robot-hardware", action="store_true",
                        help="Also recreate robot-hardware first and load the arm controller inactive")
    parser.add_argument("--hardware-unresponsive", action="store_true",
                        help="Skip the active-controller check when the controller manager is unreachable")
    parser.add_argument("--execute", action="store_true", help="Recreate the services")
    parser.add_argument("--confirm-robot-stopped", action="store_true",
                        help="Operator confirms the arm is stationary and the workspace is clear")
    parser.add_argument("--stage-timeout", type=int, default=180)
    args = parser.parse_args(argv)
    try:
        if args.stage_timeout <= 0:
            raise ConfigurationError("--stage-timeout must be positive")
        compose = load_mapping(args.compose)
        order = recovery_order(compose, args.include_robot_hardware)
        controller = compose["services"].get(HARDWARE, {}).get("x-rpp-inactive-controller")
        for index, name in enumerate(order, 1):
            print(f"{index}. recreate {name}", flush=True)
            if name == HARDWARE:
                print(f"   then load {controller['name']} inactive (no motion activation)", flush=True)
        if not args.execute:
            print("Preview only. No containers changed.")
            return 0
        if not args.confirm_robot_stopped:
            raise ConfigurationError("--execute requires --confirm-robot-stopped")
        base = _compose(args.compose)
        subprocess.run([*base, "config", "--quiet"], check=True, timeout=30)
        if HARDWARE in order and not args.hardware_unresponsive:
            check_arm_controller_inactive(base, controller, 30)
        for name in order:
            print(f"Recreating {name}", flush=True)
            subprocess.run(
                [*base, "up", "-d", "--no-deps", "--no-build", "--pull", "never",
                 "--force-recreate", "--wait", "--wait-timeout", str(args.stage_timeout), name],
                check=True, timeout=args.stage_timeout + 30,
            )
            if name == HARDWARE:
                print(f"Loading {controller['name']} inactive; no activation requested", flush=True)
                result = _shell(base, HARDWARE, INACTIVE_SETUP, controller["name"],
                                controller["manager"], timeout=args.stage_timeout)
                if result.returncode != 0:
                    raise ConfigurationError(
                        "Inactive controller setup failed. If robot-hardware logs show a reflex "
                        "(e.g. communication_constraints_violation), clear it in Franka Desk, then "
                        "rerun with --include-robot-hardware.\n" + (result.stderr or result.stdout)[-2000:]
                    )
        print("Recovery complete. Confirm /mode_orchestrator/status before requesting motion.")
        return 0
    except (ConfigurationError, OSError, ValueError, subprocess.SubprocessError) as error:
        print(f"Recovery stopped: {error}\nRemaining services were not recreated.", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
