#!/usr/bin/env python3
# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Validate robot description packages against the generic robot contract.

The validator checks the shape of the namespaced configuration schema and the
files that the contract references. It does not check robot-specific
semantics.

Example:
    validate_contract_config.py my_robot_description --config-file default_params.yaml
"""

import argparse
import sys
from pathlib import Path
from typing import Any

import yaml
from ament_index_python.packages import get_package_share_directory
from ament_index_python.packages import PackageNotFoundError

REQUIRED_KEYS = (
    'ROBOT_TYPE',
    'ROBOT_JOINT_GROUPS',
    'ROBOT_STATE_PUB_FREQ',
    'CONTROL_LOOP_RATE',
    'IK_PUB_RATE',
    'IK_CMD_TIMEOUT_SEC',
    'IK_METHOD',
    'IK_SHOW_STATS',
)
REQUIRED_BLOCKS = ('ROBOT', 'DESCRIPTION', 'SIMULATION', 'SIM_DRIVER', 'REAL_DRIVER')
# Flavors of the intel_peg solver of policy_execution_guardrails.
IK_METHODS = ('intel_peg', 'intel_peg_dense_cached_rr', 'intel_peg_dense_cached', 'intel_peg_dense')
# Prefix of the retired solver keys, renamed to IK_PEG_*.
LEGACY_IK_PREFIX = 'IK_FAST_DENSE_'
# IK keys that no longer configure anything. They are reported as warnings.
UNUSED_IK_KEYS = (
    'IK_ACTIVATE_SERVICE',
    'IK_JOINT_LIMIT_MARGIN',
    'IK_ENABLE_JOINT_VELOCITY_LIMITS',
    'ESDF_MESSAGE_TYPE',
    'ESDF_UNKNOWN_POLICY',
    'ESDF_TF_TIMEOUT_SEC',
    'ESDF_REQUIRE_TF',
    'ESDF_MESH_DEDUPLICATION_RESOLUTION',
    'ESDF_MESH_REFRESH_PERIOD',
    'ESDF_FAIL_CLOSED_UNTIL_READY',
    'ESDF_ENABLE_PROXY_CONSTRAINTS',
)
REQUIRED_CONTROLLER_MANAGER_FILE = 'controller_manager.yaml'
# Top-level keys of the retired flat schema. They are rejected, not translated.
LEGACY_KEYS = (
    'ROBOT_HW_LAUNCH_PKG',
    'ROBOT_HW_LAUNCHFILE',
    'ROBOT_HW_LAUNCHFILE_SIM',
    'SIM_PREFIX',
    'SIM_CONFIG',
    'SIM_TIMESTEP',
    'SIM_SUBSTEPS',
    'SIM_PAUSED',
    'SIM_ENGINE',
    'DEFAULT_TF_PREFIX',
    'DEFAULT_IS_SIMULATION',
    'DEFAULT_SHOW_GUI',
    'DEFAULT_USE_FAKE_HARDWARE',
    'ROBOT_ID',
    'MOVEIT',
    'OVERRIDE_ROBOT_DISABLED_COLLISIONS_LINK_INDICES',
)
# Keys that select one controllers file per mode in a mode-conditional entry.
MODE_CONDITIONAL_KEYS = ('true', 'false', 'default', True, False)
DRIVER_BLOCKS = ('SIM_DRIVER', 'REAL_DRIVER')

Messages = list[str]


def _load_yaml(path: Path) -> dict[str, Any]:
    """Load a YAML mapping from disk.

    Args:
        path: File to read.

    Returns:
        The parsed mapping, or an empty dict for an empty file.
    """
    return yaml.safe_load(path.read_text(encoding='utf-8')) or {}


def _as_mapping(value: Any) -> dict[str, Any]:
    """Return the value when it is a mapping, otherwise an empty dict."""
    return value if isinstance(value, dict) else {}


def _package_share(errors: Messages, package_name: str, source: str, field: str) -> Path | None:
    """Resolve a ROS package share directory, recording an error if missing.

    Args:
        errors: Error list to append to.
        package_name: ROS package name to look up.
        source: Label of the config file being validated.
        field: Config field that names the package.

    Returns:
        The share directory, or None when the package cannot be resolved.
    """
    if not package_name:
        errors.append(f"{source}: '{field}' is empty")
        return None
    try:
        return Path(get_package_share_directory(package_name))
    except PackageNotFoundError:
        errors.append(f"{source}: package '{package_name}' from '{field}' was not found")
        return None


def _check_file(errors: Messages, path: Path, source: str, field: str) -> None:
    """Record an error when the referenced file does not exist."""
    if not path.is_file():
        errors.append(f"{source}: '{field}' does not exist: {path}")


def _check_schema(params: dict[str, Any], source: str, errors: Messages) -> None:
    """Check required keys, required blocks, and retired keys."""
    for key in REQUIRED_KEYS:
        if key not in params:
            errors.append(f"{source}: missing required key '{key}'")

    for key in REQUIRED_BLOCKS:
        if key not in params:
            errors.append(f"{source}: missing required block '{key}'")
        elif not isinstance(params[key], dict):
            errors.append(f"{source}: '{key}' must be a mapping")

    for key in LEGACY_KEYS:
        if key in params:
            errors.append(f"{source}: legacy config key '{key}' is no longer supported")


def _check_ik_keys(params: dict[str, Any], source: str, errors: Messages,
                   warnings: Messages) -> None:
    """Check the IK solver flavor and report the renamed and unused IK keys."""
    if 'IK_METHOD' in params and params['IK_METHOD'] not in IK_METHODS:
        errors.append(f"{source}: IK_METHOD '{params['IK_METHOD']}' is not one of {IK_METHODS}")
    for key in params:
        if str(key).startswith(LEGACY_IK_PREFIX):
            errors.append(f"{source}: '{key}' was renamed to "
                          f"'IK_PEG_{key[len(LEGACY_IK_PREFIX):]}'")
        elif key in UNUSED_IK_KEYS:
            warnings.append(f"{source}: '{key}' is not used by the IK and can be removed")


def _check_description(
    params: dict[str, Any], config_package: str, source: str, errors: Messages
) -> None:
    """Check that the robot xacro entry point exists."""
    description = _as_mapping(params.get('DESCRIPTION'))
    share = _package_share(
        errors, description.get('package', config_package), source, 'DESCRIPTION.package'
    )
    if share is None:
        return

    xacro_name = str(description.get('xacro', f"{params.get('ROBOT_TYPE', '')}.urdf.xacro"))
    xacro_path = Path(xacro_name)
    if not xacro_path.is_absolute():
        xacro_path = share / 'urdf' / xacro_name
    _check_file(errors, xacro_path, source, 'DESCRIPTION.xacro')


def _check_simulation(
    params: dict[str, Any], package_share: Path, source: str, errors: Messages
) -> None:
    """Check that the simulation scene config exists."""
    sim_config = str(_as_mapping(params.get('SIMULATION')).get('config', ''))
    if not sim_config:
        errors.append(f"{source}: 'SIMULATION.config' is empty")
        return
    scene_path = Path(sim_config)
    if not scene_path.is_absolute():
        scene_path = package_share / 'config' / sim_config
    _check_file(errors, scene_path, source, 'SIMULATION.config')


def _check_drivers(params: dict[str, Any], source: str, errors: Messages) -> None:
    """Check the package and launch file of the simulation and real drivers."""
    for block_name in DRIVER_BLOCKS:
        block = _as_mapping(params.get(block_name))
        share = _package_share(
            errors, block.get('package', ''), source, f'{block_name}.package'
        )
        if share is None:
            continue
        launch_file = str(block.get('launch_file', ''))
        _check_file(
            errors, share / 'launch' / launch_file, source, f'{block_name}.launch_file'
        )


def _check_controller_manager(package_share: Path, source: str, errors: Messages) -> None:
    """Check the controller manager config that the control launch loads."""
    _check_file(
        errors,
        package_share / 'config' / REQUIRED_CONTROLLER_MANAGER_FILE,
        source,
        'config/controller_manager.yaml',
    )


def _controller_candidates(value: Any) -> list[Any]:
    """List the controllers files a joint group may load for any mode."""
    if isinstance(value, dict):
        return [value[key] for key in MODE_CONDITIONAL_KEYS if key in value]
    return [value]


def _check_joint_groups(
    params: dict[str, Any],
    package_share: Path,
    source: str,
    errors: Messages,
    warnings: Messages,
) -> None:
    """Check the joint group definitions and their controllers files."""
    joint_groups = params.get('ROBOT_JOINT_GROUPS', {})
    if not isinstance(joint_groups, dict) or not joint_groups:
        errors.append(f"{source}: 'ROBOT_JOINT_GROUPS' must be a non-empty mapping")
        return

    for group_name, group_config in joint_groups.items():
        if not isinstance(group_config, dict):
            errors.append(f"{source}: group '{group_name}' must be a mapping")
            continue
        for key in ('indices', 'joint_names'):
            if key not in group_config:
                errors.append(f"{source}: group '{group_name}' missing '{key}'")
        if 'controllers_config_file' not in group_config:
            warnings.append(f"{source}: group '{group_name}' has no controllers_config_file")
            continue
        field = f'ROBOT_JOINT_GROUPS.{group_name}.controllers_config_file'
        for candidate in _controller_candidates(group_config['controllers_config_file']):
            _check_file(errors, package_share / 'config' / str(candidate), source, field)


def validate_package(config_package: str, config_file: str) -> tuple[Messages, Messages]:
    """Validate one robot description package against the contract.

    Args:
        config_package: ROS package that holds the robot configuration.
        config_file: Configuration file name under the package config directory.

    Returns:
        A tuple of (errors, warnings). The package is valid when errors is empty.
    """
    errors: Messages = []
    warnings: Messages = []

    package_share = _package_share(errors, config_package, config_package, 'robot_config_pkg')
    if package_share is None:
        return errors, warnings

    config_path = package_share / 'config' / config_file
    source = f'{config_package}/{config_file}'
    if not config_path.is_file():
        errors.append(f"{config_package}: 'config file' does not exist: {config_path}")
        return errors, warnings

    params = _load_yaml(config_path)
    _check_schema(params, source, errors)
    _check_ik_keys(params, source, errors, warnings)
    if errors:
        return errors, warnings

    _check_description(params, config_package, source, errors)
    _check_simulation(params, package_share, source, errors)
    _check_drivers(params, source, errors)
    _check_controller_manager(package_share, source, errors)
    _check_joint_groups(params, package_share, source, errors, warnings)
    return errors, warnings


def main(argv: list[str] | None = None) -> int:
    """Run the validator from the command line.

    Args:
        argv: Command-line arguments. Defaults to ``sys.argv[1:]``.

    Returns:
        0 when every package is valid, 1 otherwise.
    """
    parser = argparse.ArgumentParser(
        description='Validate generic_robot_description contract config packages'
    )
    parser.add_argument(
        'robot_config_pkg', nargs='+', help='Robot config package(s) to validate'
    )
    parser.add_argument(
        '--config-file',
        default='default_params.yaml',
        help='Config file name under each package config directory',
    )
    args = parser.parse_args(argv)

    has_errors = False
    for package_name in args.robot_config_pkg:
        errors, warnings = validate_package(package_name, args.config_file)
        for warning in warnings:
            print(f'WARNING: {warning}')
        if errors:
            has_errors = True
            for error in errors:
                print(f'ERROR: {error}', file=sys.stderr)
        else:
            print(f'OK: {package_name}/{args.config_file}')
    return 1 if has_errors else 0


if __name__ == '__main__':
    sys.exit(main())
