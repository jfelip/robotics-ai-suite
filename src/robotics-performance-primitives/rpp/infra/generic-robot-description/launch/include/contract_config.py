# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Reads the robot contract configuration shared by the generic launch files.

The configuration is a namespaced YAML file in the config directory of a robot
package. The helpers in this module resolve the runtime values, the description
and driver blocks, and the launch arguments that the robot package receives.
"""

import os
import string
from pathlib import Path
from typing import Any

import yaml
from ament_index_python.packages import get_package_share_directory

EMPTY_VALUES = (None, '')
MODE_KEYS = ('common', 'simulation', 'sim', 'real', 'hardware')
# Simulation transport prefix used when neither a launch argument nor the config sets one.
DEFAULT_SIM_PREFIX = 'physics_sim'


class _SafeFormatDict(dict):
    """Format mapping that keeps unknown placeholders unchanged."""

    def __missing__(self, key: str) -> str:
        return '{' + key + '}'


def _first_value(*values: Any) -> Any:
    """Return the first value that is neither None nor an empty string."""
    for value in values:
        if value not in EMPTY_VALUES:
            return value
    return ''


def _as_string(value: Any) -> str:
    """Convert a YAML scalar to the string used in launch arguments."""
    if isinstance(value, bool):
        return str(value).lower()
    if value is None:
        return ''
    return str(value)


def as_bool(value: Any, default: bool = False) -> bool:
    """Interprets a launch argument or config value as a boolean.

    Args:
        value: Value to interpret. Strings 1, true, yes and on mean True.
        default: Result for None and empty values.

    Returns:
        The boolean value.
    """
    if value in EMPTY_VALUES:
        return default
    if isinstance(value, bool):
        return value
    return str(value).strip().lower() in ('1', 'true', 'yes', 'on')


def load_contract(robot_config_pkg: str, robot_config_file: str) -> dict[str, Any]:
    """Load the robot configuration file of a robot package.

    Args:
        robot_config_pkg: ROS package that holds the configuration.
        robot_config_file: File name in the config directory of that package.

    Returns:
        A dict with the package, its share directory, the file and its parsed params.

    Raises:
        FileNotFoundError: If the configuration file does not exist.
    """
    package_share = get_package_share_directory(robot_config_pkg)
    config_path = Path(package_share) / 'config' / robot_config_file
    if not config_path.is_file():
        raise FileNotFoundError(f'Configuration file {config_path} not found.')
    params = yaml.safe_load(config_path.read_text(encoding='utf-8')) or {}
    return {
        'package': robot_config_pkg,
        'package_share': package_share,
        'config_file': robot_config_file,
        'config_path': str(config_path),
        'params': params,
    }


def robot_type(contract: dict[str, Any]) -> str:
    """Return the robot type, which names the URDF files."""
    return contract['params']['ROBOT_TYPE']


def robot_id_default(contract: dict[str, Any]) -> str:
    """Return the robot identifier from the ROBOT block, or the robot type."""
    robot = contract['params'].get('ROBOT', {}) or {}
    return _first_value(robot.get('id'), robot_type(contract))


def tf_prefix_default(contract: dict[str, Any]) -> str:
    """Return the TF prefix of the robot when no launch argument sets one."""
    robot = contract['params'].get('ROBOT', {}) or {}
    if robot.get('default_tf_prefix') is not None:
        return _as_string(robot['default_tf_prefix'])
    robot_id = robot_id_default(contract)
    return f'{robot_id}_' if robot_id else ''


def resolve_runtime(contract: dict[str, Any], launch_values: dict[str, Any]) -> dict[str, Any]:
    """Resolve the runtime values from the launch arguments and the ROBOT block.

    Args:
        contract: Loaded robot contract.
        launch_values: Launch argument values that may override the ROBOT defaults.

    Returns:
        The runtime values: identifiers, simulation mode, GUI and hardware options.
    """
    robot = contract['params'].get('ROBOT', {}) or {}
    tf_prefix = _first_value(launch_values.get('tf_prefix'), tf_prefix_default(contract))
    robot_id = _first_value(
        launch_values.get('robot_id'),
        robot.get('id'),
        tf_prefix.rstrip('_'),
        robot_type(contract),
    )
    is_simulation = as_bool(
        _first_value(
            launch_values.get('is_simulation'),
            robot.get('default_is_simulation'),
            'true',
        ),
        default=True,
    )
    use_fake_hardware = as_bool(
        _first_value(
            launch_values.get('use_fake_hardware'),
            robot.get('default_use_fake_hardware'),
            'false',
        ),
        default=False,
    )
    show_gui = _first_value(launch_values.get('show_gui'), robot.get('default_show_gui'), 'true')
    debug_gui = _first_value(launch_values.get('debug_gui'), robot.get('default_debug_gui'),
                             'false')
    start_control_controllers = _first_value(
        launch_values.get('start_control_controllers'), 'true')

    return {
        'robot_id': robot_id,
        'tf_prefix': tf_prefix,
        'is_simulation': is_simulation,
        'show_gui': _as_string(show_gui),
        'debug_gui': _as_string(debug_gui),
        'use_fake_hardware': use_fake_hardware,
        'use_fake_hardware_str': str(use_fake_hardware).lower(),
        'start_control_controllers': _as_string(start_control_controllers),
        'enable_real_robot_control': not is_simulation,
    }


def description_package(contract: dict[str, Any]) -> str:
    """Return the ROS package that holds the robot xacro description."""
    description = contract['params'].get('DESCRIPTION', {}) or {}
    return _first_value(description.get('package'), contract['package'])


def description_xacro_path(contract: dict[str, Any]) -> str:
    """Return the path of the robot xacro entry point.

    Args:
        contract: Loaded robot contract.

    Returns:
        The absolute xacro path, resolved in the DESCRIPTION package share.
    """
    description = contract['params'].get('DESCRIPTION', {}) or {}
    xacro_file = _first_value(description.get('xacro'), f'{robot_type(contract)}.urdf.xacro')
    if os.path.isabs(xacro_file):
        return xacro_file
    package_share = get_package_share_directory(description_package(contract))
    return os.path.join(package_share, 'urdf', xacro_file)


def simulation_config(contract: dict[str, Any], sim_config_override: str = '') -> dict[str, str]:
    """Return the SIMULATION block, with the scene config overridden when given."""
    simulation = contract['params'].get('SIMULATION', {}) or {}
    return {
        'prefix': _first_value(simulation.get('prefix'), ''),
        'config': _first_value(sim_config_override, simulation.get('config'), ''),
        'timestep': _first_value(simulation.get('timestep'), ''),
        'substeps': _first_value(simulation.get('substeps'), ''),
        'engine': _first_value(simulation.get('engine'), ''),
        'paused': _first_value(simulation.get('paused'), 'false'),
    }


def prefix_link_name(name: str, tf_prefix: str) -> str:
    """Return a link name with the robot TF prefix, applied only once.

    Args:
        name: Link name as written in the robot configuration.
        tf_prefix: TF prefix of the robot instance, empty for none.

    Returns:
        The prefixed link name, or the name unchanged when there is no prefix.
    """
    if not name or not tf_prefix or name.startswith(tf_prefix):
        return name
    return f'{tf_prefix}{name}'


def apply_sim_prefix(simulation: dict[str, str], override: str = '') -> dict[str, str]:
    """Return the SIMULATION block with the effective simulation prefix.

    The launch argument wins over SIMULATION.prefix, which wins over the default.
    Every launch file of the stack uses this value, so one setting reaches all of them.

    Args:
        simulation: Block returned by simulation_config.
        override: Value of the sim_prefix launch argument, empty when unset.

    Returns:
        A copy of the block whose prefix is never empty.
    """
    prefix = _first_value(override.strip(), simulation.get('prefix'), DEFAULT_SIM_PREFIX)
    return {**simulation, 'prefix': prefix}


def driver_config(contract: dict[str, Any], mode: str) -> dict[str, Any]:
    """Return the driver block of a mode.

    Args:
        contract: Loaded robot contract.
        mode: 'simulation' selects SIM_DRIVER; any other value selects REAL_DRIVER.

    Returns:
        The driver package, its launch file and the launch arguments.
    """
    block_name = 'SIM_DRIVER' if mode == 'simulation' else 'REAL_DRIVER'
    block = contract['params'].get(block_name, {}) or {}
    return {
        'package': _first_value(block.get('package')),
        'launch_file': _first_value(block.get('launch_file')),
        'args': block.get('launch_args', {}) or {},
    }


def moveit_config(contract: dict[str, Any]) -> dict[str, Any]:
    """Return the PLANNING block with its defaults filled in."""
    planning = contract['params'].get('PLANNING', {}) or {}
    return {
        'package': planning.get('package', ''),
        'launch_file': planning.get('launch_file', 'move_group.launch.py'),
        'launch_args': planning.get('launch_args', {}) or {},
        'enabled': planning.get('enabled', 'auto'),
    }


def merge_mode_args(args_block: Any, mode: str) -> dict[str, Any]:
    """Merge the launch argument blocks that apply to a mode.

    Direct keys and the common block apply to every mode. The simulation or the
    real block is added for the matching mode.

    Args:
        args_block: Launch argument mapping from the config.
        mode: 'simulation' or 'real'.

    Returns:
        The merged arguments.
    """
    if not isinstance(args_block, dict):
        return {}
    merged = {key: value for key, value in args_block.items() if key not in MODE_KEYS}
    merged.update(args_block.get('common', {}) or {})
    if mode == 'simulation':
        merged.update(args_block.get('simulation', {}) or {})
        merged.update(args_block.get('sim', {}) or {})
    else:
        merged.update(args_block.get('real', {}) or {})
        merged.update(args_block.get('hardware', {}) or {})
    return merged


def render_value(value: Any, context: dict[str, Any]) -> str:
    """Render a config value, expanding {when} conditions and {placeholders}.

    Args:
        value: Scalar, list, or a {when, true, false} / {value} mapping.
        context: Values that replace the placeholders.

    Returns:
        The rendered string.
    """
    if isinstance(value, dict):
        if 'when' in value:
            condition = as_bool(context.get(value['when']), default=False)
            branch = 'true' if condition else 'false'
            if branch in value:
                return render_value(value[branch], context)
            # YAML parses unquoted true/false keys as booleans.
            if condition in value:
                return render_value(value[condition], context)
            return render_value(value.get('default', ''), context)
        if 'value' in value:
            return render_value(value['value'], context)
    if isinstance(value, (list, tuple)):
        return ','.join(render_value(item, context) for item in value)

    rendered = _as_string(value)
    try:
        return string.Formatter().vformat(rendered, (), _SafeFormatDict(context))
    except Exception:
        return rendered


def render_args(args_block: Any, mode: str, context: dict[str, Any]) -> dict[str, str]:
    """Render the launch arguments of a mode, dropping the unset ones."""
    return {
        key: render_value(value, context)
        for key, value in merge_mode_args(args_block, mode).items()
        if value is not None
    }


def description_xacro_args(contract: dict[str, Any], mode: str,
                           context: dict[str, Any]) -> dict[str, str]:
    """Return the xacro arguments of the DESCRIPTION block for a mode."""
    description = contract['params'].get('DESCRIPTION', {}) or {}
    return render_args(description.get('xacro_args', {}) or {}, mode, context)


def driver_launch_args(contract: dict[str, Any], mode: str,
                       context: dict[str, Any]) -> dict[str, str]:
    """Return the launch arguments of the driver of a mode."""
    return render_args(driver_config(contract, mode)['args'], mode, context)


def append_xacro_args(command: list[str], args: dict[str, str]) -> list[str]:
    """Append key:=value xacro arguments to a command and returns it."""
    for key, value in args.items():
        command.append(f' {key}:={value}')
    return command


def context_for_args(contract: dict[str, Any], runtime: dict[str, Any],
                     simulation: dict[str, str]) -> dict[str, str]:
    """Build the placeholder context that config values can reference."""
    context = {
        'robot_type': robot_type(contract),
        'robot_id': runtime['robot_id'],
        'robot_ns': runtime['robot_id'],
        'tf_prefix': runtime['tf_prefix'],
        'is_simulation': str(runtime['is_simulation']).lower(),
        'use_fake_hardware': runtime['use_fake_hardware_str'],
        'start_control_controllers': runtime['start_control_controllers'],
        'show_gui': runtime['show_gui'],
        'debug_gui': runtime['debug_gui'],
        'sim_prefix': simulation['prefix'],
        'sim_config': simulation['config'],
        'sim_engine': simulation['engine'],
    }
    context['enable_real_robot_control'] = str(runtime['enable_real_robot_control']).lower()
    return context
