# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Execute one declared service with platform environment derived from YAML."""

import json
import os
from pathlib import Path
import sys


def main() -> None:
    """Replace the entrypoint; never build packages or invoke a shell command."""
    if len(sys.argv) != 2:
        raise SystemExit("Expected exactly one service name")
    config = json.loads(Path("/etc/rpp/runtime.json").read_text())
    if config.get("schema_version") != 1:
        raise SystemExit("Unsupported runtime configuration")
    service = config["services"][sys.argv[1]]
    command = service["argv"]
    if not command or not all(isinstance(arg, str) for arg in command):
        raise SystemExit("Invalid runtime command")
    environment = dict(os.environ)
    environment.update(config["environment"])
    environment.update(service.get("environment", {}))
    os.execvpe(command[0], command, environment)


if __name__ == "__main__":
    main()
