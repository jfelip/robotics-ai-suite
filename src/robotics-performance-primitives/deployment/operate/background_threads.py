# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Demote controller-manager threads that share the control loop's real-time priority.

libfranka raises the thread that opens the robot connection to the highest real-time
priority, and every thread that one creates afterwards inherits it. The controller
manager then runs dozens of background threads at the control loop's priority. They starve
the kernel's per-CPU housekeeping threads, which can stall robot traffic long enough for
the robot to abort with a communication reflex.

Staged bring-up pipes this file into the robot-hardware container, so it uses only the
standard library and runs as the container's user. The control loop is recognised as the
one thread at the top priority that runs at the control rate; every other thread at that
priority becomes an ordinary thread. Threads at lower real-time priorities are left alone.
"""

import argparse
import json
import os
import re
import sys
import time
from pathlib import Path

PROC = Path("/proc")
RUNTIME_CONFIG = Path("/etc/rpp/runtime.json")
# The kernel cuts thread names to 15 characters.
PROCESS_NAME = "ros2_control_node"[:15]
REALTIME_POLICIES = (os.SCHED_FIFO, os.SCHED_RR)
SAMPLE_S = 1.0
DEFAULT_CONTROL_RATE_HZ = 1000.0
# Accept the control loop within +-25% of its configured rate for pre-demotion
# scheduling jitter.
CONTROL_RATE_TOLERANCE = 0.25
UPDATE_RATE_RE = re.compile(r"^\s*update_rate\s*:\s*([0-9]+(?:\.[0-9]+)?)\b", re.MULTILINE)


class DemotionError(RuntimeError):
    """The threads to demote could not be determined or changed safely."""


def configured_control_rate() -> float:
    """Return the controller manager's configured update_rate in Hz, if available."""
    try:
        runtime = json.loads(RUNTIME_CONFIG.read_text())
        argv = runtime["services"]["robot-hardware"]["argv"]
    except (OSError, ValueError, KeyError, TypeError):
        return DEFAULT_CONTROL_RATE_HZ
    for arg in argv:
        if isinstance(arg, str) and arg.startswith("controllers_yaml:="):
            controllers_path = Path(arg.split(":=", 1)[1])
            try:
                match = UPDATE_RATE_RE.search(controllers_path.read_text())
            except OSError:
                return DEFAULT_CONTROL_RATE_HZ
            if match:
                return float(match.group(1))
    return DEFAULT_CONTROL_RATE_HZ


def select_background(
    threads: list[tuple[int, int, float]],
    control_rate_hz: float = DEFAULT_CONTROL_RATE_HZ,
) -> tuple[int | None, list[int]]:
    """Return the control-loop thread and the threads to demote.

    ``threads`` holds ``(tid, priority, runs_per_second)`` for each real-time thread.
    """
    if control_rate_hz <= 0:
        raise DemotionError(f"Expected a positive control rate; got {control_rate_hz}")
    if not threads:
        return None, []
    top = max(priority for _, priority, _ in threads)
    peers = sorted((thread for thread in threads if thread[1] == top),
                   key=lambda thread: thread[2], reverse=True)
    if len(peers) == 1:
        return peers[0][0], []
    low = control_rate_hz * (1.0 - CONTROL_RATE_TOLERANCE)
    high = control_rate_hz * (1.0 + CONTROL_RATE_TOLERANCE)
    matches = [thread for thread in peers if low <= thread[2] <= high]
    if len(matches) != 1:
        raise DemotionError(
            f"Cannot confirm the {control_rate_hz:.0f} Hz control loop among {len(peers)} "
            f"threads at priority {top} "
            f"(busiest ran {peers[0][2]:.0f} and {peers[1][2]:.0f} times per second)")
    loop = matches[0]
    others = [thread for thread in peers if thread[0] != loop[0]]
    busiest_other = others[0]
    if busiest_other[2] * 2 > loop[2]:
        raise DemotionError(
            f"Cannot tell the control loop apart among {len(peers)} threads at priority {top} "
            f"(loop candidate ran {loop[2]:.0f} and another thread ran "
            f"{busiest_other[2]:.0f} times per second)")
    return loop[0], [tid for tid, _, _ in others]


def controller_manager_pid() -> int:
    """Return the process ID of the one running controller manager."""
    found = []
    for entry in PROC.iterdir():
        if not entry.name.isdigit():
            continue
        try:
            name = (entry / "comm").read_text().strip()
        except OSError:
            continue
        if name == PROCESS_NAME:
            found.append(int(entry.name))
    if len(found) != 1:
        raise DemotionError(f"Expected one {PROCESS_NAME} process; found {found}")
    return found[0]


def _run_count(pid: int, tid: int) -> int:
    return int((PROC / str(pid) / "task" / str(tid) / "schedstat").read_text().split()[2])


def realtime_threads(pid: int) -> list[tuple[int, int, float]]:
    """Sample each real-time thread's priority and how often it runs."""
    priorities = {}
    for task in (PROC / str(pid) / "task").iterdir():
        tid = int(task.name)
        if os.sched_getscheduler(tid) in REALTIME_POLICIES:
            priorities[tid] = os.sched_getparam(tid).sched_priority
    before = {tid: _run_count(pid, tid) for tid in priorities}
    started = time.monotonic()
    time.sleep(SAMPLE_S)
    elapsed = time.monotonic() - started
    if elapsed <= 0:
        raise DemotionError(f"Non-positive sampling interval: {elapsed}")
    return [(tid, priority, (_run_count(pid, tid) - before[tid]) / elapsed)
            for tid, priority in priorities.items()]


def demote(tids: list[int]) -> None:
    """Make each thread an ordinary thread and confirm that it took effect."""
    for tid in tids:
        os.sched_setscheduler(tid, os.SCHED_OTHER, os.sched_param(0))
    left = [tid for tid in tids if os.sched_getscheduler(tid) != os.SCHED_OTHER]
    if left:
        raise DemotionError(f"Threads still at real-time priority after demotion: {left}")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--control-rate",
        type=float,
        default=None,
        help="Expected control-loop frequency in Hz (defaults to controllers.yaml or 1000 Hz)",
    )
    args = parser.parse_args(argv)
    try:
        control_rate_hz = (
            args.control_rate if args.control_rate is not None else configured_control_rate()
        )
        pid = controller_manager_pid()
        loop, background = select_background(realtime_threads(pid), control_rate_hz)
        demote(background)
    except (DemotionError, OSError, ValueError) as error:
        print(f"Background-thread demotion failed: {error}", file=sys.stderr)
        return 1
    print(f"Controller manager {pid}: control loop thread {loop} keeps its priority; "
          f"demoted {len(background)} background threads")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
