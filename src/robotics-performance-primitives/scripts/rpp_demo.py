#!/usr/bin/env python3
# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Start, inspect, or stop the Docker simulated demo for a rendered site."""

from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_SITE = "sim-manipulation"
DEFAULT_STAGE_TIMEOUT_S = 120


def resolve_compose_file(repo_root: Path, site: str) -> Path:
    """Resolve a site name or site directory path to its rendered compose.yaml."""
    candidate = Path(site).expanduser()
    if candidate.is_file():
        return candidate.resolve()
    if candidate.is_dir():
        return (candidate / "rendered" / "compose.yaml").resolve()
    return (repo_root / "sites" / site / "rendered" / "compose.yaml").resolve()


def build_command(
    action: str,
    compose_file: Path,
    stage_timeout: int = DEFAULT_STAGE_TIMEOUT_S,
) -> list[str]:
    """Build the underlying bring-up or docker compose command for an action."""
    compose = str(compose_file)
    if action == "up":
        return [
            sys.executable,
            "-m",
            "deployment.operate.bringup",
            "--compose",
            compose,
            "--execute",
            "--confirm-exclusive-ownership",
            "--stage-timeout",
            str(stage_timeout),
        ]
    if action == "preview":
        return [
            sys.executable,
            "-m",
            "deployment.operate.bringup",
            "--compose",
            compose,
        ]
    if action == "down":
        return ["docker", "compose", "-f", compose, "down", "--remove-orphans"]
    if action == "status":
        return ["docker", "compose", "-f", compose, "ps"]
    raise ValueError(f"Unsupported action: {action}")


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    """Parse command-line arguments for the Docker demo runner."""
    parser = argparse.ArgumentParser(
        description="Start, inspect, or stop the Docker simulated demo.",
    )
    parser.add_argument(
        "command",
        nargs="?",
        default="up",
        choices=["up", "down", "status", "preview"],
        help="Action to run (default: up).",
    )
    parser.add_argument(
        "--site",
        default=DEFAULT_SITE,
        help="Site name under sites/ or path to a site directory (default: sim-manipulation).",
    )
    parser.add_argument(
        "--stage-timeout",
        type=int,
        default=DEFAULT_STAGE_TIMEOUT_S,
        help=f"Seconds to wait per bring-up stage (default: {DEFAULT_STAGE_TIMEOUT_S}).",
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    """Run the requested Docker demo action."""
    args = parse_args(argv)
    compose_file = resolve_compose_file(REPO_ROOT, args.site)
    if not compose_file.is_file():
        print(
            f"[RPP] Rendered compose file not found: {compose_file}\n"
            f"[RPP] Run setup first: ./scripts/rpp_setup.py --site {args.site}",
            file=sys.stderr,
        )
        return 1
    command = build_command(args.command, compose_file, stage_timeout=args.stage_timeout)
    result = subprocess.run(command, cwd=REPO_ROOT, check=False)
    return result.returncode


if __name__ == "__main__":
    sys.exit(main())
