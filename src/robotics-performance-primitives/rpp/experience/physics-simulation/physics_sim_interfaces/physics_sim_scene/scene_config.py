# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Load physics simulation scene YAML files with relative and cross-package includes."""

from pathlib import Path
import re
from typing import Any, Callable, Dict, Iterable, List, Optional

import yaml

try:
    from ament_index_python.packages import (
        get_package_share_directory,
        PackageNotFoundError,
    )
except ImportError:  # pragma: no cover
    get_package_share_directory = None

    class PackageNotFoundError(Exception):
        """Fallback exception when ament_index_python is unavailable."""


PACKAGE_URI_PREFIX = 'package://'
VAR_PATTERN = re.compile(r'\$\{([^}]+)\}')


def _merge_scene_values(base: Any, override: Any, key: Optional[str] = None) -> Any:
    """Recursively merge scene dicts and concatenate 'bodies' lists."""
    if isinstance(base, dict) and isinstance(override, dict):
        merged = dict(base)
        for child_key, value in override.items():
            merged[child_key] = (
                _merge_scene_values(merged[child_key], value, child_key)
                if child_key in merged
                else value
            )
        return merged
    if key == 'bodies' and isinstance(base, list) and isinstance(override, list):
        return base + override
    return override


def _include_paths(value: Any) -> Iterable[str]:
    """Validate and normalize the scene 'include'/'includes' field."""
    if isinstance(value, str):
        return (value,)
    if isinstance(value, list) and all(isinstance(item, str) for item in value):
        return value
    raise ValueError("Scene 'include' must be a path or a list of paths")


def _lookup_package_share(
    package_name: str,
    package_resolver: Optional[Callable[[str], str]] = None,
) -> Optional[Path]:
    """Resolve a ROS 2 package share directory, returning None if unknown."""
    resolver = package_resolver or get_package_share_directory
    if resolver is None or not package_name:
        return None
    try:
        return Path(resolver(package_name)).resolve()
    except (PackageNotFoundError, KeyError, LookupError, ValueError):
        return None


def resolve_scene_path(
    path_spec: str,
    base_dir: Optional[Path] = None,
    package_resolver: Optional[Callable[[str], str]] = None,
) -> Path:
    """Resolve an absolute, relative, 'package://', or '<pkg>/...' scene path.

    Args:
        path_spec: Raw file path or ROS package-relative path string.
        base_dir: Directory used to resolve relative filesystem paths.
        package_resolver: Optional callable mapping package name to share dir.

    Returns:
        Resolved Path (caller verifies existence).
    """
    if path_spec.startswith(PACKAGE_URI_PREFIX):
        rest = path_spec[len(PACKAGE_URI_PREFIX):]
        pkg_name, sep, rel_path = rest.partition('/')
        if not pkg_name or not sep or not rel_path:
            raise ValueError(f"Invalid package URI '{path_spec}'")
        share_dir = _lookup_package_share(pkg_name, package_resolver)
        if share_dir is None:
            raise FileNotFoundError(
                f"ROS package '{pkg_name}' referenced by '{path_spec}' was not found"
            )
        return (share_dir / rel_path).resolve()

    raw_path = Path(path_spec).expanduser()
    if raw_path.is_absolute():
        return raw_path.resolve()

    if base_dir is not None:
        relative_candidate = (base_dir / raw_path).resolve()
        if relative_candidate.is_file():
            return relative_candidate

    # Try '<pkg_name>/<rel_path>' matching BodySpawner.find_ros_resource().
    pkg_name, sep, rel_path = path_spec.partition('/')
    if sep and pkg_name and pkg_name not in ('.', '..') and rel_path:
        share_dir = _lookup_package_share(pkg_name, package_resolver)
        if share_dir is not None:
            pkg_candidate = (share_dir / rel_path).resolve()
            if pkg_candidate.is_file():
                return pkg_candidate

    if base_dir is not None:
        return (base_dir / raw_path).resolve()
    return raw_path.resolve()


def _load_raw_scene(
    path: Path,
    include_stack: List[Path],
    package_resolver: Optional[Callable[[str], str]] = None,
) -> Dict[str, Any]:
    """Load a scene file and recursively merge its includes."""
    if path in include_stack:
        cycle = ' -> '.join(str(item) for item in include_stack + [path])
        raise ValueError(f'Circular scene include: {cycle}')

    with path.open('r', encoding='utf-8') as config_stream:
        scene = yaml.safe_load(config_stream) or {}
    if not isinstance(scene, dict):
        raise ValueError(f'Scene config must contain a mapping: {path}')

    merged: Dict[str, Any] = {}
    includes = scene.pop('include', scene.pop('includes', []))
    for include in _include_paths(includes):
        include_file = resolve_scene_path(
            include,
            base_dir=path.parent,
            package_resolver=package_resolver,
        )
        if not include_file.is_file():
            raise FileNotFoundError(
                f"Scene include '{include}' from '{path}' does not exist"
            )
        merged = _merge_scene_values(
            merged,
            _load_raw_scene(include_file, include_stack + [path], package_resolver),
        )
    return _merge_scene_values(merged, scene)


def _substitute_vars(value: Any, variables: Dict[str, Any]) -> Any:
    """Substitute ${var} placeholders recursively across YAML structures."""
    if isinstance(value, dict):
        return {key: _substitute_vars(item, variables) for key, item in value.items()}
    if isinstance(value, list):
        return [_substitute_vars(item, variables) for item in value]
    if isinstance(value, str):
        return VAR_PATTERN.sub(
            lambda match: str(variables.get(match.group(1), match.group(0))),
            value,
        )
    return value


def load_scene_config(
    config_file: str,
    extra_variables: Optional[Dict[str, Any]] = None,
    package_resolver: Optional[Callable[[str], str]] = None,
) -> Dict[str, Any]:
    """Load a scene YAML and merge all relative and cross-package includes.

    Args:
        config_file: Path (or package URI / '<pkg>/...' spec) to the scene file.
        extra_variables: Optional variable overrides applied during substitution.
        package_resolver: Optional callable mapping package name to share dir.

    Returns:
        Merged and variable-substituted scene dictionary.
    """
    resolved = resolve_scene_path(config_file, package_resolver=package_resolver)
    scene = _load_raw_scene(resolved, [], package_resolver=package_resolver)
    variables: Dict[str, Any] = {
        key: value
        for key, value in scene.items()
        if isinstance(value, (str, int, float, bool))
    }
    if extra_variables:
        variables.update(extra_variables)
    return _substitute_vars(scene, variables)
