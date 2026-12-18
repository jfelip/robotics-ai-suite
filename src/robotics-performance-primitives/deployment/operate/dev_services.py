# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Start, stop and inspect the services of a rendered site from a terminal in the dev container.

Every command comes from the rendered runtime.json that the images execute, so a service started
here runs the same argv and environment as under compose. The rendered compose.yaml supplies the
bind mounts: container paths in the argv and environment are replaced by their sources, so the
workspace, site bundle and models are used in place. Render the site inside the dev container,
so the mounts are container paths:

    python3 -m deployment.render.compose --config sites/sim-manipulation/site.yaml \\
        --output sites/sim-manipulation/rendered --profile full
    python3 -m deployment.operate.dev_services --compose sites/sim-manipulation/rendered/compose.yaml list
    python3 -m deployment.operate.dev_services --compose ... start --with-deps sim-scene
"""

import argparse
import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import time

import yaml

DEFAULT_STATE = Path("/tmp/rpp-dev-services")
STOP_GRACE_S = 20.0


class ServiceError(Exception):
    """A request that cannot be served; the message is shown to the developer."""


def load_plan(compose_path: Path) -> dict:
    """Read the rendered compose file and the runtime.json next to it."""
    if not compose_path.is_file() or not (compose_path.parent / "runtime.json").is_file():
        site = compose_path.parent.parent / "site.yaml"
        raise ServiceError(
            f"{compose_path.parent} is not a rendered site. Render it first, into a new directory: "
            f"python3 -m deployment.render.compose --config {site} --output <new directory>")
    compose = yaml.safe_load(compose_path.read_text(encoding="utf-8"))
    if not isinstance(compose, dict) or not isinstance(compose.get("services"), dict):
        raise ServiceError(f"{compose_path} has no services")
    runtime = json.loads((compose_path.parent / "runtime.json").read_text(encoding="utf-8"))
    if runtime.get("schema_version") != 1 or not isinstance(runtime.get("services"), dict):
        raise ServiceError("Unsupported runtime.json next to the compose file")
    return {"compose": compose, "runtime": runtime, "directory": compose_path.parent}


def _mount_pairs(compose: dict, state: Path) -> dict[str, str]:
    """Map every container path that a service mounts to where the dev container can see it."""
    pairs: dict[str, str] = {}
    for service in compose["services"].values():
        for volume in service.get("volumes", []):
            if isinstance(volume, dict) and volume.get("type") == "bind":
                pairs.setdefault(volume["target"], volume["source"])
        for entry in service.get("tmpfs", []):
            # Compose tmpfs mounts do not exist here; give each one a directory in the state folder.
            target = str(entry).split(":", 1)[0]
            pairs.setdefault(target, str(state / "mounts" / target.strip("/").replace("/", "_")))
    return pairs


def _mapper(pairs: dict[str, str]):
    """Return a function that rewrites container paths in argv or environment values."""
    if not pairs:
        return lambda text: text
    targets = sorted(pairs, key=len, reverse=True)
    # A target may follow "//" as in file:///etc/rpp/dds.xml, so only word characters and dots
    # before it stop a match; that keeps /home/x/etc/rpp from matching.
    pattern = re.compile(r"(?<![\w.])(" + "|".join(re.escape(t) for t in targets) + r")(?=/|$|[\s:,\"'])")
    return lambda text: pattern.sub(lambda match: pairs[match.group(1)], text)


def service_argv(plan: dict, name: str, state: Path) -> tuple[list[str], dict[str, str]]:
    """Return the argv and environment for a service, with container paths mapped to dev paths."""
    runtime = plan["runtime"]
    service = runtime["services"][name]
    mapper = _mapper(_mount_pairs(plan["compose"], state))
    argv = [mapper(arg) for arg in service["argv"]]
    environment = {key: mapper(str(value)) for key, value in runtime.get("environment", {}).items()}
    environment.update({key: mapper(str(value)) for key, value in service.get("environment", {}).items()})
    return argv, environment


def dependencies(plan: dict, name: str) -> list[str]:
    """Services that the compose file starts before this one."""
    return list(plan["compose"]["services"].get(name, {}).get("depends_on") or {})


def _pid_file(state: Path, name: str) -> Path:
    return state / "pids" / f"{name}.json"


def _is_running(pid: int) -> bool:
    try:
        with open(f"/proc/{pid}/stat", encoding="utf-8") as stat:
            # The state field follows the parenthesised command name; zombies do not count as running.
            return stat.read().rsplit(")", 1)[1].split()[0] != "Z"
    except (OSError, IndexError):
        return False


def status(name: str, state: Path) -> dict | None:
    """Return the record of a running service, or None when it is stopped."""
    path = _pid_file(state, name)
    if not path.is_file():
        return None
    record = json.loads(path.read_text(encoding="utf-8"))
    if _is_running(record["pid"]):
        return record
    path.unlink(missing_ok=True)
    return None


def start(plan: dict, name: str, state: Path, with_deps: bool = False) -> str:
    """Start one service in its own process group. Returns a one-line result for the terminal."""
    if name not in plan["runtime"]["services"]:
        raise ServiceError(f"{name} is not in this site's runtime. Render the site with a profile that includes it.")
    running = status(name, state)
    if running:
        return f"{name}: already running (pid {running['pid']})"
    if with_deps:
        for dependency in dependencies(plan, name):
            if dependency in plan["runtime"]["services"] and not status(dependency, state):
                print(start(plan, dependency, state, with_deps=True))
    argv, environment = service_argv(plan, name, state)
    if not argv:
        raise ServiceError(f"{name}: empty command")
    program = argv[0]
    if not ("/" in program and os.path.exists(program)) and shutil.which(program, path=environment.get("PATH")) is None:
        raise ServiceError(
            f"{name}: {program} is not in this dev container. It is installed in another image; "
            "run that service with compose, or build the package into the workspace.")
    for mount in plan["compose"]["services"].get(name, {}).get("tmpfs", []):
        Path(_mapper(_mount_pairs(plan["compose"], state))(str(mount).split(":", 1)[0])).mkdir(
            parents=True, exist_ok=True)
    env = {**os.environ, **environment}
    if "AMENT_PREFIX_PATH" not in env:
        raise ServiceError("ROS is not sourced: run `source /opt/ros/jazzy/setup.bash` and "
                           "`source ~/rpp-ws/install/setup.bash` first.")
    logs = state / "logs"
    logs.mkdir(parents=True, exist_ok=True)
    with open(logs / f"{name}.log", "ab") as log:
        log.write(f"--- start {time.strftime('%H:%M:%S')}: {' '.join(argv)}\n".encode())
        process = subprocess.Popen(argv, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    (state / "pids").mkdir(parents=True, exist_ok=True)
    _pid_file(state, name).write_text(json.dumps({"pid": process.pid, "argv": argv}), encoding="utf-8")
    return f"{name}: started (pid {process.pid}); log {logs / (name + '.log')}"


def stop(name: str, state: Path) -> str:
    """Stop a service: SIGINT, then SIGTERM, then SIGKILL, to its whole process group."""
    record = status(name, state)
    if record is None:
        return f"{name}: not running"
    group = record["pid"]
    for sig, wait in ((signal.SIGINT, 10.0), (signal.SIGTERM, STOP_GRACE_S - 10.0), (signal.SIGKILL, 2.0)):
        try:
            os.killpg(group, sig)
        except ProcessLookupError:
            break
        deadline = time.monotonic() + wait
        while time.monotonic() < deadline and _is_running(group):
            time.sleep(0.2)
        if not _is_running(group):
            break
    _pid_file(state, name).unlink(missing_ok=True)
    return f"{name}: stopped"


def listing(plan: dict, state: Path) -> list[str]:
    lines = []
    for name in sorted(plan["runtime"]["services"]):
        record = status(name, state)
        state_text = f"running (pid {record['pid']})" if record else "stopped"
        lines.append(f"{name:<22} {state_text}")
    return lines


def tail(name: str, state: Path, lines: int) -> str:
    path = state / "logs" / f"{name}.log"
    if not path.is_file():
        return f"{name}: no log yet"
    content = path.read_text(encoding="utf-8", errors="replace").splitlines()
    return "\n".join(content[-lines:])


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--compose", type=Path, required=True, help="rendered compose.yaml of the site")
    parser.add_argument("--state-dir", type=Path, default=DEFAULT_STATE)
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("list", help="services of this site and whether they run")
    start_parser = commands.add_parser("start", help="start services")
    start_parser.add_argument("--with-deps", action="store_true", help="also start the services they depend on")
    start_parser.add_argument("services", nargs="+")
    stop_parser = commands.add_parser("stop", help="stop services")
    stop_parser.add_argument("services", nargs="*")
    stop_parser.add_argument("--all", action="store_true", help="stop every running service")
    logs_parser = commands.add_parser("logs", help="show the last lines of a service log")
    logs_parser.add_argument("service")
    logs_parser.add_argument("--lines", type=int, default=40)
    args = parser.parse_args(argv)
    try:
        plan = load_plan(args.compose.resolve())
        state = args.state_dir
        if args.command == "list":
            print("\n".join(listing(plan, state)))
        elif args.command == "start":
            for name in args.services:
                print(start(plan, name, state, with_deps=args.with_deps))
        elif args.command == "stop":
            names = sorted(plan["runtime"]["services"]) if args.all else args.services
            if not names:
                raise ServiceError("Name a service or pass --all")
            for name in (reversed(names) if args.all else names):
                print(stop(name, state))
        elif args.command == "logs":
            print(tail(args.service, state, args.lines))
    except (ServiceError, OSError, ValueError, KeyError, yaml.YAMLError) as error:
        print(f"dev_services: {error}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
