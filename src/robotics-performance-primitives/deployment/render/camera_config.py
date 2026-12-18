# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Validate site camera identities and render native, mounted configuration."""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path, PurePosixPath
from typing import Any

import jsonschema
import yaml


class ConfigurationError(ValueError):
    """Report invalid or inconsistent deployment configuration."""


class UniqueKeyLoader(yaml.SafeLoader):
    """Reject duplicate keys instead of silently replacing configuration."""

    def construct_mapping(self, node: yaml.MappingNode, deep: bool = False) -> dict:
        result = {}
        for key_node, value_node in node.value:
            key = self.construct_object(key_node, deep=deep)
            if not isinstance(key, str):
                raise ConfigurationError("YAML mapping keys must be strings; quote camera serials")
            if key in result:
                raise ConfigurationError(f"Duplicate YAML key: {key}")
            result[key] = self.construct_object(value_node, deep=deep)
        return result


def load_mapping(path: Path) -> dict[str, Any]:
    """Read one YAML mapping with explicit, contextual errors."""
    try:
        value = yaml.load(path.read_text(encoding="utf-8"), Loader=UniqueKeyLoader)
    except (OSError, yaml.YAMLError, ConfigurationError) as error:
        raise ConfigurationError(f"{path}: {error}") from error
    if not isinstance(value, dict):
        raise ConfigurationError(f"{path}: expected a YAML mapping")
    return value


def _input_file(manifest: Path, reference: str) -> Path:
    path = Path(reference)
    return path if path.is_absolute() else manifest.parent / path


def _unique(values: list[str], field: str) -> None:
    if len(set(values)) != len(values):
        raise ConfigurationError(f"Duplicate camera {field}")


def render_camera_bundle(manifest: Path) -> dict[str, dict[str, Any]]:
    """Validate camera identities and return native config documents.

    No camera discovery, ROS calls, filesystem writes or hardware actions occur.
    Calibration matrices are copied from the device-specific input unchanged.
    """
    site = load_mapping(manifest)
    schema_path = Path(__file__).resolve().parents[1] / "schema" / "cameras.schema.json"
    schema = json.loads(schema_path.read_text(encoding="utf-8"))
    try:
        jsonschema.Draft202012Validator(schema).validate(site)
    except jsonschema.ValidationError as error:
        field = ".".join(str(part) for part in error.absolute_path) or "<root>"
        raise ConfigurationError(f"{manifest}: {field}: {error.message}") from error

    cameras = site["cameras"]
    _unique([camera["role"] for camera in cameras], "roles")
    _unique([camera["serial"] for camera in cameras], "serials")
    exterior = [camera for camera in cameras if camera["role"] != "wrist"]
    wrist = [camera for camera in cameras if camera["role"] == "wrist"]
    if not exterior or len(wrist) != 1:
        raise ConfigurationError("Expected at least one exterior USB camera and exactly one wrist D405")

    roles = {camera["role"]: camera for camera in exterior}
    # Optional: only the online-calibration service needs it, and simulated sites do not run it.
    online_path = _input_file(manifest, site["inputs"]["online_calibration"])
    online = load_mapping(online_path) if online_path.is_file() else None
    if online is not None:
        entries = online.get("cameras")
        if not isinstance(entries, list) or any(not isinstance(item, dict) for item in entries):
            raise ConfigurationError("Online calibration must contain a cameras list of mappings")
        names = [entry.get("name") for entry in entries]
        if any(not isinstance(name, str) for name in names):
            raise ConfigurationError("Each online calibration camera requires a name")
        _unique(names, "online calibration roles")
        if set(names) != set(roles):
            raise ConfigurationError("Online calibration camera roles must match the exterior camera registry")
        for entry in entries:
            camera = roles[entry["name"]]
            entry["serial_number"] = camera["serial"]
            expected = {
                "color_topic": f"/{camera['role']}/color/image_raw",
                "color_info_topic": f"/{camera['role']}/color/camera_info",
                "optical_frame": f"{camera['role']}_color_optical_frame",
                "link_frame": f"{camera['role']}_link",
            }
            for key, value in expected.items():
                if entry.get(key) != value:
                    raise ConfigurationError(f"{camera['role']}: online calibration {key} mismatch")

    policy = site["policy"]
    for role in policy["exterior_roles"]:
        if role not in roles:
            raise ConfigurationError(f"Policy exterior camera not present in registry: {role}")
    _unique(policy["exterior_roles"], "policy exterior roles")
    container_dir = site["container_config_dir"].rstrip("/")
    normalized = PurePosixPath(container_dir)
    if (not normalized.is_absolute() or str(normalized) != container_dir
            or ".." in normalized.parts or container_dir.startswith("//")
            or any(character in container_dir for character in ("\0", "\n", "\r"))):
        raise ConfigurationError("container_config_dir must be a normalized absolute Linux path")
    capture = {
        "/**": {
            "ros__parameters": {
                "camera_names": [camera["role"] for camera in cameras],
                "socket_dir": "/run/rpp/camera_shm",
                "shm_slots": 16,
                "frame_timeout_ms": 10000,
                "reconnect_attempts": 3,
                "publish_image_raw": True,
                "cameras": {
                    camera["role"]: {
                        "serial": camera["serial"],
                        "model": camera.get(
                            "model", "D405" if camera["role"] == "wrist" else "D455"
                        ),
                        "color_profile": camera.get(
                            "color_profile",
                            "424x240x30" if camera["role"] == "wrist" else "1280x720x15",
                        ),
                        "depth_profile": camera.get(
                            "depth_profile",
                            camera.get("color_profile", "424x240x30")
                            if camera["role"] == "wrist"
                            else "1280x720x15",
                        ),
                        "enable_depth": camera.get(
                            "enable_depth", camera["role"] != "wrist"
                        ),
                    }
                    for camera in cameras
                },
            }
        }
    }
    launch = {
        "schema_version": 1,
        "use_shm_compressor": True,
        "output_width": policy["output_width"],
        "output_height": policy["output_height"],
        "png_compression": policy["png_compression"],
        "exterior_roles": policy["exterior_roles"],
        "d405_parent_frame": policy["d405_parent_frame"],
    }
    documents = {
        "camera-capture.yaml": capture,
        "policy-camera-launch.yaml": launch,
    }
    if online is not None:
        documents["online-calibration.yaml"] = online
    encoded = json.dumps(documents, sort_keys=True, allow_nan=False).encode()
    documents["manifest.yaml"] = {
        "schema_version": 1,
        "deployment_id": site["deployment_id"],
        "config_sha256": hashlib.sha256(encoded).hexdigest(),
        "cameras": cameras,
        "hardware_identity_verified": False,
    }
    return documents


def main(argv: list[str] | None = None) -> int:
    """Validate configuration or write a new bundle directory."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument(
        "--output", type=Path, help="New directory; existing paths are never replaced"
    )
    args = parser.parse_args(argv)
    try:
        documents = render_camera_bundle(args.config.resolve())
        if args.output is not None:
            # Validate and serialize everything before creating the destination.
            serialized = {
                name: yaml.safe_dump(value, sort_keys=False) for name, value in documents.items()
            }
            args.output.mkdir(parents=False, exist_ok=False)
            try:
                for name, text in serialized.items():
                    (args.output / name).write_text(text, encoding="utf-8")
            except OSError:
                # A partial bundle must not be mistaken for a validated one.
                for name in serialized:
                    (args.output / name).unlink(missing_ok=True)
                args.output.rmdir()
                raise
        digest = documents["manifest.yaml"]["config_sha256"]
        print(f"Validated camera configuration: {digest}")
        return 0
    except (ConfigurationError, OSError, ValueError) as error:
        print(f"Camera configuration error: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
