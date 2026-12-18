#!/usr/bin/env python3
# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Verify locally generated YOLO26 artifacts without distributing model bytes."""

import argparse
import json
from pathlib import Path
import sys

from yolo26_generation import build_specs, sha256_file


def required_specs(profile):
    runtime = (
        build_specs(("n",), ("fp16",), (1, 2), (640,)) +
        build_specs(("x",), ("fp16",), (1,), (1280,))
    )
    baseline = build_specs(
        ("n", "s", "m", "l", "x"),
        ("fp32", "fp16", "int8"),
        (1,),
        (640,),
    )
    additions = (
        build_specs(("n",), ("fp16",), (2,), (640,)) +
        build_specs(("x",), ("fp16",), (1,), (1280,))
    )
    if profile == "baseline":
        return baseline
    if profile == "runtime_additions":
        return additions
    if profile == "runtime_ready":
        return runtime
    return baseline + additions


def safe_artifact_file(artifact, name):
    relative = Path(name)
    if relative.is_absolute() or ".." in relative.parts or len(relative.parts) != 1:
        raise ValueError("artifact manifest contains an unsafe file path")
    return artifact / relative


def verify_artifact(root, spec):
    artifact = root / spec["directory"]
    manifest_path = artifact / "artifact_manifest.json"
    if not manifest_path.is_file():
        raise ValueError("missing artifact manifest: " + str(manifest_path))
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    if manifest.get("status") != "complete":
        raise ValueError("artifact is not complete: " + str(artifact))
    identity = manifest.get("identity", {})
    for key in ("size", "precision", "batch", "resolution", "directory", "file"):
        if identity.get(key) != spec[key]:
            raise ValueError(
                "artifact identity mismatch for " + str(artifact) + ": " + key)
    records = manifest.get("files")
    if not isinstance(records, list) or not records:
        raise ValueError("artifact file manifest is empty: " + str(artifact))
    names = set()
    for record in records:
        name = record.get("file")
        if not isinstance(name, str) or name in names:
            raise ValueError("artifact file name is invalid or duplicated")
        names.add(name)
        path = safe_artifact_file(artifact, name)
        if not path.is_file():
            raise ValueError("artifact file is missing: " + str(path))
        if path.stat().st_size != record.get("bytes"):
            raise ValueError("artifact byte count mismatch: " + str(path))
        if sha256_file(path) != record.get("sha256"):
            raise ValueError("artifact SHA-256 mismatch: " + str(path))
    expected = {
        spec["file"] + ".xml",
        spec["file"] + ".bin",
        "metadata.yaml",
    }
    if not expected.issubset(names):
        raise ValueError("artifact lacks required model files: " + str(artifact))


def verify_tree(root, profile):
    root = Path(root)
    specs = required_specs(profile)
    for spec in specs:
        verify_artifact(root, spec)
    return len(specs)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--models-dir", required=True)
    parser.add_argument(
        "--profile", choices=(
            "baseline", "runtime_additions", "runtime_ready",
            "full_matrix", "ready_to_run"),
        default="runtime_ready")
    args = parser.parse_args()
    try:
        count = verify_tree(Path(args.models_dir).resolve(), args.profile)
    except (OSError, ValueError, json.JSONDecodeError) as error:
        print("model verification failed: " + str(error), file=sys.stderr)
        return 1
    print("verified model artifacts: " + str(count))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
