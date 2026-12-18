# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Build all candidate image families sequentially from approved local source pins."""

import argparse
from pathlib import Path
import subprocess
import sys

from deployment.build.build_runtime import DEFAULT_SOURCES
from deployment.render.source_manifest import load_manifest


def commands(sources: Path, network: str, verify_only: bool) -> list[list[str]]:
    """Use the existing pinned builders; never execute paths through a shell."""
    manifest = load_manifest(sources.resolve())
    result = [[sys.executable, "-m", "deployment.build.build_runtime", "--sources", str(manifest.path),
               "--family", family, "--build-network", network]
              for family in manifest.data["families"]]
    if verify_only:
        for command in result:
            command.append("--verify-only")
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sources", type=Path, default=DEFAULT_SOURCES)
    parser.add_argument("--build-network", choices=["default", "host"], default="default")
    parser.add_argument("--verify-only", action="store_true")
    args = parser.parse_args(argv)
    try:
        for command in commands(args.sources, args.build_network, args.verify_only):
            subprocess.run(command, check=True, timeout=3600)
        return 0
    except (OSError, ValueError, KeyError, subprocess.SubprocessError) as error:
        print(f"Release build failed: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
