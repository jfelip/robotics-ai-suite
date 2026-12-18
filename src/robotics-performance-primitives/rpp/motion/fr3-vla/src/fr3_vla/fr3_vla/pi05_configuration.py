# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Validated startup settings for the installed Pi0.5 runtime."""

import argparse
import math
import sys
from pathlib import Path

import yaml

_DEPLOYMENT_REQUIRED = frozenset({"schema_version", "runtime_config", "model", "task", "device"})
_DEPLOYMENT_OPTIONAL = frozenset({
    "headless", "dry_run", "duration_s", "execution", "auto_complete",
    "ready_timeout_s", "latency_window_s", "dump_dir",
})
_DEFAULT_DUMP_DIR = Path("/tmp/pi05_obs")


class _UniqueKeyLoader(yaml.SafeLoader):
    """YAML loader that rejects non-string and duplicate mapping keys."""

    def construct_mapping(self, node, deep=False):
        result = {}
        for key_node, value_node in node.value:
            key = self.construct_object(key_node, deep=deep)
            if not isinstance(key, str) or key in result:
                raise ValueError(f"Invalid or duplicate configuration key: {key!r}")
            result[key] = self.construct_object(value_node, deep=deep)
        return result


def _mapping(path: Path) -> dict:
    with path.open(encoding="utf-8") as handle:
        value = yaml.load(handle, Loader=_UniqueKeyLoader)
    if not isinstance(value, dict):
        raise ValueError(f"{path}: expected a YAML mapping")
    return value


def _relative(base: Path, value: str) -> Path:
    path = Path(value)
    return path if path.is_absolute() else base / path


def _is_valid_number(key: str, value) -> bool:
    """Finite and non-negative; only ``duration_s`` may be zero."""
    return (
        not isinstance(value, bool) and isinstance(value, (int, float))
        and math.isfinite(value) and value >= 0
        and (key == "duration_s" or value != 0)
    )


def _validate_deployment(path: Path, data: dict) -> None:
    _validate_required_fields(path, data)
    _validate_optional_fields(path, data)


def _validate_required_fields(path: Path, data: dict) -> None:
    keys = data.keys()
    if _DEPLOYMENT_REQUIRED - keys or keys - _DEPLOYMENT_REQUIRED - _DEPLOYMENT_OPTIONAL:
        raise ValueError(f"{path}: missing or unknown deployment fields")
    if type(data["schema_version"]) is not int or data["schema_version"] != 1:
        raise ValueError(f"{path}: unsupported schema_version")
    for key in ("runtime_config", "model", "task", "device"):
        if not isinstance(data[key], str) or not data[key].strip():
            raise ValueError(f"{path}: {key} must be a nonempty string")


def _validate_optional_fields(path: Path, data: dict) -> None:
    for key in ("headless", "dry_run", "auto_complete"):
        if key in data and type(data[key]) is not bool:
            raise ValueError(f"{path}: {key} must be a boolean")
    for key in ("duration_s", "ready_timeout_s", "latency_window_s"):
        if key in data and not _is_valid_number(key, data[key]):
            raise ValueError(f"{path}: invalid {key}")
    if data.get("execution", "async") not in ("async", "sync"):
        raise ValueError(f"{path}: execution must be async or sync")
    if "dump_dir" in data and (
        not isinstance(data["dump_dir"], str) or not data["dump_dir"].strip()
    ):
        raise ValueError(f"{path}: dump_dir must be a nonempty path")


def load_deployment(path: Path) -> dict:
    """Read startup configuration without loading ROS or inference libraries."""
    data = _mapping(path)
    _validate_deployment(path, data)
    data["runtime_config"] = _relative(path.parent, data["runtime_config"])
    data["model"] = _relative(path.parent, data["model"])
    if not data["runtime_config"].is_file():
        raise ValueError(f"Runtime configuration missing: {data['runtime_config']}")
    if not data["model"].is_dir():
        raise ValueError(f"Model directory missing: {data['model']}")
    if "dump_dir" in data:
        data["dump_dir"] = _relative(path.parent, data["dump_dir"])
    return data


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Pi0.5 leader runtime; starts disarmed")
    parser.add_argument("--deployment-config", type=Path)
    parser.add_argument("--model")
    parser.add_argument("--task")
    parser.add_argument("--device", default="GPU")
    parser.add_argument("--config", type=Path)
    parser.add_argument("--duration", type=float, default=0.0)
    parser.add_argument("--execution", choices=["async", "sync"], default="async")
    parser.add_argument("--request-threshold", type=float)
    parser.add_argument("--speed-scale", type=float)
    parser.add_argument("--action-mode", choices=["joint_velocity", "joint_position"])
    parser.add_argument("--position-encoding", choices=["absolute", "delta"])
    parser.add_argument("--home-on-start", action="store_true",
                        help="Explicit legacy startup homing; prohibited in deployment mode")
    parser.add_argument("--auto-complete", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--no-tui", action="store_true",
                        help="Headless service; waits for explicit start request")
    parser.add_argument("--ready-timeout", type=float, default=120.0)
    parser.add_argument("--latency-window-s", type=float, default=2.0)
    parser.add_argument("--dump-dir", type=Path, default=_DEFAULT_DUMP_DIR)
    return parser


def _apply_deployment(
    parser: argparse.ArgumentParser, args: argparse.Namespace, argv: list[str] | None
) -> None:
    """Fill ``args`` from the deployment file, which must be the only argument."""
    tokens = list(sys.argv[1:] if argv is None else argv)
    if len(tokens) not in (1, 2) or not tokens[0].startswith("--deployment-config"):
        parser.error("--deployment-config cannot be combined with runtime CLI overrides")
    try:
        data = load_deployment(args.deployment_config.resolve())
    except (OSError, ValueError, yaml.YAMLError) as error:
        parser.error(str(error))
    args.config = data["runtime_config"]
    args.model = str(data["model"])
    args.task = data["task"]
    args.device = data["device"]
    args.no_tui = data.get("headless", True)
    args.dry_run = data.get("dry_run", False)
    args.duration = data.get("duration_s", 0.0)
    args.execution = data.get("execution", "async")
    args.auto_complete = data.get("auto_complete", True)
    args.ready_timeout = data.get("ready_timeout_s", 120.0)
    args.latency_window_s = data.get("latency_window_s", 2.0)
    args.dump_dir = data.get("dump_dir", _DEFAULT_DUMP_DIR)


def _complete_legacy_args(parser: argparse.ArgumentParser, args: argparse.Namespace) -> None:
    """Validate explicit command arguments and default to the installed runtime config."""
    if not args.model or not args.task or not args.task.strip():
        parser.error("--model and --task are required without --deployment-config")
    if args.config is None:
        from ament_index_python.packages import get_package_share_directory

        args.config = Path(get_package_share_directory("fr3_vla")) / "config/pi05_runtime.yaml"
    for key in ("duration", "ready_timeout", "latency_window_s"):
        value = getattr(args, key)
        if not math.isfinite(value) or value < 0 or (key != "duration" and value == 0):
            parser.error(f"--{key.replace('_', '-')} is invalid")


def parse_runtime_args(argv: list[str] | None = None) -> argparse.Namespace:
    """Parse either a deployment file or explicit legacy command arguments."""
    parser = _build_parser()
    args = parser.parse_args(argv)
    if args.no_tui and args.home_on_start:
        parser.error("Headless startup cannot home automatically; use an explicit operation")
    if args.deployment_config is not None:
        # Deployment configuration is authoritative, not an additional override layer.
        _apply_deployment(parser, args, argv)
    else:
        _complete_legacy_args(parser, args)
    return args


def load_runtime_config(path: Path) -> dict:
    """Load node settings; never silently substitute an empty configuration."""
    return _mapping(path)
