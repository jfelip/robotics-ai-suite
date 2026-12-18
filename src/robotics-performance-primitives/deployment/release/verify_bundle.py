# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Verify a frozen candidate and optionally load its image archive; never start containers."""

import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys


def sha256(path: Path) -> str:
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def verify(path: Path) -> dict:
    """Validate every listed file and require core manifests to be checksum-covered."""
    root = path.resolve()
    seen = set()
    for line in (root / "SHA256SUMS").read_text().splitlines():
        checksum, name = line.split("  ", 1)
        target = (root / name).resolve()
        if (not target.is_relative_to(root) or target == root or name in seen
                or len(checksum) != 64 or not all(c in "0123456789abcdef" for c in checksum)):
            raise ValueError(f"Invalid checksum entry: {name}")
        seen.add(name)
        if sha256(target) != checksum:
            raise ValueError(f"Checksum mismatch: {name}")
    if not {"manifest.json", "runtime.sources.yaml"} <= seen:
        raise ValueError("Bundle lacks checksum-covered release manifests")
    manifest = json.loads((root / "manifest.json").read_text())
    if manifest.get("status") != "pre-cutover-candidate":
        raise ValueError("Unsupported release manifest")
    if "image_archive" in manifest:
        archive = manifest["image_archive"]
        if archive["path"] not in seen or sha256(root / archive["path"]) != archive["sha256"]:
            raise ValueError("Image archive missing or checksum mismatch")
    return manifest


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bundle", type=Path, required=True)
    parser.add_argument("--load-images", action="store_true",
                        help="Explicitly restore archived local images, never start services")
    args = parser.parse_args(argv)
    try:
        manifest = verify(args.bundle)
        if args.load_images:
            if "image_archive" not in manifest:
                raise ValueError("Candidate does not contain an image archive")
            archive = args.bundle / manifest["image_archive"]["path"]
            subprocess.run(["docker", "image", "load", "-i", str(archive)], check=True, timeout=900)
            for image in manifest["images"].values():
                actual = subprocess.run(
                    ["docker", "image", "inspect", "--format", "{{.Id}}", image["tag"]],
                    check=True, capture_output=True, text=True,
                ).stdout.strip()
                if actual != image["id"]:
                    raise ValueError(f"Restored image identity differs: {image['tag']}")
        print("PASS: bundle checksums verified; no services started or motion authorized")
        return 0
    except (OSError, ValueError, KeyError, subprocess.SubprocessError) as error:
        print(f"Bundle verification failed: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
