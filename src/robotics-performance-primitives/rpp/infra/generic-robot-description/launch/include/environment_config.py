# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Load and compose modular RPP Environment manifests into physics Scenes."""

import copy
import hashlib
import json
from pathlib import Path
import tempfile
from typing import Any, Callable, Dict, List, Optional, Sequence

from physics_sim_scene.scene_config import load_scene_config, resolve_scene_path
import yaml

DEFAULT_SIM_ENGINE = 'mujoco'
DEFAULT_SIM_PREFIX = 'physics_sim'
DEFAULT_SIM_TIMESTEP = 0.004166
DEFAULT_SIM_SUBSTEPS = 1
DEFAULT_ROBOT_POS = (0.0, 0.0, 0.0)
DEFAULT_ROBOT_ROT = (0.0, 0.0, 0.0, 1.0)
DEFAULT_ROBOT_CONFIG_FILE = 'default_params.yaml'
DEFAULT_TASK_RUNNER_PKG = 'rpp_env_core'
DEFAULT_TASK_RUNNER_EXEC = 'rpp_task_runner'
COMPOSED_SCENE_DIR = Path(tempfile.gettempdir()) / 'rpp_composed_environments'


def _as_float_list(values: Sequence[Any], expected_len: int, field_name: str) -> List[float]:
    """Validate and convert a numeric vector field."""
    if not isinstance(values, (list, tuple)) or len(values) != expected_len:
        raise ValueError(f"Field '{field_name}' must contain {expected_len} numbers")
    return [float(item) for item in values]


def parse_vector_override(raw: str, expected_len: int, field_name: str) -> List[float]:
    """Parse a comma- or JSON-formatted numeric vector CLI override."""
    text = raw.strip()
    if text.startswith('['):
        parsed = json.loads(text)
    else:
        parsed = [part.strip() for part in text.split(',') if part.strip()]
    return _as_float_list(parsed, expected_len, field_name)


def _normalize_robot_entry(raw_entry: Dict[str, Any]) -> Dict[str, Any]:
    """Validate and apply defaults to one robot placement entry."""
    if not isinstance(raw_entry, dict):
        raise ValueError('Each entry in robots must be a mapping')
    config_pkg = str(raw_entry.get('config_pkg', '')).strip()
    if not config_pkg:
        raise ValueError("Robot entry requires 'config_pkg'")
    name = str(raw_entry.get('name', '')).strip() or config_pkg
    tf_prefix = raw_entry.get('tf_prefix')
    if tf_prefix is None:
        tf_prefix = f'{name}_'
    else:
        tf_prefix = str(tf_prefix)

    pos = _as_float_list(raw_entry.get('pos', DEFAULT_ROBOT_POS), 3, f'robots[{name}].pos')
    rot = _as_float_list(raw_entry.get('rot', DEFAULT_ROBOT_ROT), 4, f'robots[{name}].rot')
    joint_values_raw = raw_entry.get('joint_values')
    joint_values = (
        [float(v) for v in joint_values_raw]
        if joint_values_raw is not None
        else None
    )

    return {
        'name': name,
        'tf_prefix': tf_prefix,
        'config_pkg': config_pkg,
        'config_file': str(raw_entry.get('config_file', DEFAULT_ROBOT_CONFIG_FILE)),
        'scene': str(raw_entry.get('scene', '')).strip(),
        'base_link': str(raw_entry.get('base_link', '')).strip(),
        'pos': pos,
        'rot': rot,
        'fixed': bool(raw_entry.get('fixed', True)),
        'joint_values': joint_values,
        'custom_options': dict(raw_entry.get('custom_options', {}) or {}),
    }


def _normalize_simulation_block(raw_sim: Dict[str, Any]) -> Dict[str, Any]:
    """Return normalized simulation options for an Environment manifest."""
    sim = dict(raw_sim or {})
    return {
        'engine': str(sim.get('engine', DEFAULT_SIM_ENGINE)),
        'prefix': str(sim.get('prefix', DEFAULT_SIM_PREFIX)),
        'timestep': float(sim.get('timestep', DEFAULT_SIM_TIMESTEP)),
        'substeps': int(sim.get('substeps', DEFAULT_SIM_SUBSTEPS)),
        'paused': bool(sim.get('paused', False)),
        'show_gui': bool(sim.get('show_gui', False)),
        'debug_gui': bool(sim.get('debug_gui', False)),
    }


def load_environment_manifest(
    env_file: str = '',
    overrides: Optional[Dict[str, Any]] = None,
    package_resolver: Optional[Callable[[str], str]] = None,
) -> Dict[str, Any]:
    """Load an Environment YAML manifest and apply optional CLI overrides.

    Args:
        env_file: Optional path or '<pkg>/...' spec to an Environment manifest YAML.
        overrides: Optional overrides for cell, task_props, robot, task, or simulation.
        package_resolver: Optional callable mapping ROS package names to share dirs.

    Returns:
        Normalized Environment manifest dictionary.
    """
    raw: Dict[str, Any] = {}
    base_dir: Optional[Path] = None
    if env_file:
        resolved = resolve_scene_path(env_file, package_resolver=package_resolver)
        if not resolved.is_file():
            raise FileNotFoundError(f"Environment manifest '{env_file}' does not exist")
        raw = yaml.safe_load(resolved.read_text(encoding='utf-8')) or {}
        if not isinstance(raw, dict):
            raise ValueError(f'Environment manifest must be a mapping: {resolved}')
        base_dir = resolved.parent

    overrides = dict(overrides or {})
    simulation = _normalize_simulation_block(raw.get('simulation', {}))
    for key in ('engine', 'prefix', 'paused', 'show_gui', 'debug_gui'):
        if overrides.get(key) not in (None, ''):
            simulation[key] = overrides[key]

    cell = dict(raw.get('cell', {}) or {})
    if overrides.get('cell_scene'):
        cell['scene'] = str(overrides['cell_scene'])

    task_props = dict(raw.get('task_props', {}) or {})
    if overrides.get('task_props_scene'):
        task_props['scene'] = str(overrides['task_props_scene'])

    raw_robots = list(raw.get('robots', []) or [])
    single_robot_overrides = (
        'robot_name', 'robot_pos', 'robot_rot', 'robot_fixed',
    )
    has_single_overrides = any(
        overrides.get(key) not in (None, '') for key in single_robot_overrides
    )
    if overrides.get('robot_config_pkg'):
        single_robot: Dict[str, Any] = {
            'config_pkg': overrides['robot_config_pkg'],
            'config_file': overrides.get('robot_config_file') or DEFAULT_ROBOT_CONFIG_FILE,
        }
        if overrides.get('robot_name'):
            single_robot['name'] = overrides['robot_name']
        if overrides.get('robot_pos') is not None:
            single_robot['pos'] = overrides['robot_pos']
        if overrides.get('robot_rot') is not None:
            single_robot['rot'] = overrides['robot_rot']
        if overrides.get('robot_fixed') is not None:
            single_robot['fixed'] = overrides['robot_fixed']
        raw_robots = [single_robot]
    elif has_single_overrides:
        if len(raw_robots) != 1:
            raise ValueError(
                'robot_name/robot_pos/robot_rot/robot_fixed overrides without '
                f'robot_config_pkg require a single-robot manifest (found {len(raw_robots)})'
            )
        target_robot = copy.deepcopy(raw_robots[0])
        if overrides.get('robot_name'):
            old_name = str(target_robot.get('name', '')).strip()
            new_name = str(overrides['robot_name']).strip()
            target_robot['name'] = new_name
            old_tf_prefix = target_robot.get('tf_prefix')
            if old_tf_prefix is None or old_tf_prefix == f'{old_name}_':
                target_robot['tf_prefix'] = f'{new_name}_'
        if overrides.get('robot_pos') is not None:
            target_robot['pos'] = overrides['robot_pos']
        if overrides.get('robot_rot') is not None:
            target_robot['rot'] = overrides['robot_rot']
        if overrides.get('robot_fixed') is not None:
            target_robot['fixed'] = overrides['robot_fixed']
        raw_robots = [target_robot]

    robots = [_normalize_robot_entry(entry) for entry in raw_robots]
    seen_names = set()
    for robot in robots:
        if robot['name'] in seen_names:
            raise ValueError(f"Duplicate robot name '{robot['name']}' in Environment manifest")
        seen_names.add(robot['name'])

    task = dict(raw.get('task', {}) or {})
    if overrides.get('task_plugin'):
        task['plugin'] = str(overrides['task_plugin'])

    return {
        'name': str(raw.get('name', 'unnamed_environment')),
        'base_dir': str(base_dir) if base_dir is not None else '',
        'simulation': simulation,
        'cell': cell,
        'task_props': task_props,
        'robots': robots,
        'task': task if task.get('plugin') else {},
    }


def _resolve_fragment_path(
    scene_spec: str,
    base_dir: Optional[Path],
    package_resolver: Optional[Callable[[str], str]],
) -> Path:
    """Resolve a scene fragment path relative to the manifest or a ROS package."""
    resolved = resolve_scene_path(
        scene_spec,
        base_dir=base_dir,
        package_resolver=package_resolver,
    )
    if not resolved.is_file():
        raise FileNotFoundError(f"Scene fragment '{scene_spec}' was not found ({resolved})")
    return resolved


def _apply_robot_placement(
    robot_bodies: List[Dict[str, Any]],
    robot_cfg: Dict[str, Any],
    multi_robot: bool = False,
) -> List[Dict[str, Any]]:
    """Apply Environment pose, mobility, naming, and joint overrides to robot bodies."""
    updated: List[Dict[str, Any]] = []
    agent_applied = False
    robot_name = str(robot_cfg['name'])
    for body in robot_bodies:
        entry = copy.deepcopy(body)
        if entry.get('agent', False) and not agent_applied:
            entry['name'] = robot_name
            entry['frame_prefix'] = robot_cfg['tf_prefix']
            entry['pos'] = list(robot_cfg['pos'])
            entry['rot'] = list(robot_cfg['rot'])
            entry['fixed'] = bool(robot_cfg['fixed'])
            if robot_cfg['joint_values'] is not None:
                entry['joint_values'] = list(robot_cfg['joint_values'])
            if robot_cfg['custom_options']:
                merged_opts = dict(entry.get('custom_options', {}) or {})
                merged_opts.update(robot_cfg['custom_options'])
                entry['custom_options'] = merged_opts
            agent_applied = True
        if multi_robot and isinstance(entry.get('sensors'), list):
            for sensor in entry['sensors']:
                if not isinstance(sensor, dict) or sensor.get('type') != 'camera':
                    continue
                sname = str(sensor.get('name', '')).strip()
                if sname and not sname.startswith(f'{robot_name}/') and not sname.startswith(
                    f'{robot_name}_'
                ):
                    sensor['name'] = f'{robot_name}/{sname}'
        updated.append(entry)
    return updated


def _resolve_robot_scene_spec(
    robot_cfg: Dict[str, Any],
    package_resolver: Optional[Callable[[str], str]],
) -> str:
    """Resolve a robot's scene YAML path from explicit config or robot contract."""
    if robot_cfg.get('scene'):
        return robot_cfg['scene']
    contract_path = resolve_scene_path(
        f"{robot_cfg['config_pkg']}/config/{robot_cfg['config_file']}",
        package_resolver=package_resolver,
    )
    if not contract_path.is_file():
        raise FileNotFoundError(
            f"Robot contract '{contract_path}' not found for '{robot_cfg['name']}'"
        )
    params = yaml.safe_load(contract_path.read_text(encoding='utf-8')) or {}
    sim_block = params.get('SIMULATION') or {}
    sim_cfg = sim_block.get('robot_scene') or sim_block.get('config', '')
    if not sim_cfg:
        raise ValueError(
            f"Robot '{robot_cfg['name']}' has no explicit scene and no "
            'SIMULATION.robot_scene or SIMULATION.config'
        )
    if '/' in sim_cfg or sim_cfg.startswith('package://'):
        return sim_cfg
    return f"{robot_cfg['config_pkg']}/config/{sim_cfg}"


def compose_environment_scene(
    manifest: Dict[str, Any],
    package_resolver: Optional[Callable[[str], str]] = None,
) -> Dict[str, Any]:
    """Compose Cell, Robot Configurations, and Task Props into one physics Scene.

    Args:
        manifest: Normalized Environment manifest from load_environment_manifest().
        package_resolver: Optional callable mapping ROS package names to share dirs.

    Returns:
        Combined scene dictionary ready for physics_sim and physics_sim_view.
    """
    base_dir = Path(manifest['base_dir']) if manifest.get('base_dir') else None
    composed: Dict[str, Any] = {'bodies': []}

    def _merge_fragment(fragment: Dict[str, Any]) -> None:
        composed['bodies'].extend(fragment.get('bodies', []) or [])
        for key, value in fragment.items():
            if key in ('bodies', 'include', 'includes'):
                continue
            if key == 'lights' and isinstance(composed.get('lights'), list) and isinstance(
                value, list
            ):
                composed['lights'] = composed['lights'] + value
            else:
                composed[key] = copy.deepcopy(value)

    cell_scene = (manifest.get('cell') or {}).get('scene', '')
    if cell_scene:
        cell_path = _resolve_fragment_path(cell_scene, base_dir, package_resolver)
        _merge_fragment(load_scene_config(str(cell_path), package_resolver=package_resolver))

    robots = manifest.get('robots', [])
    multi_robot = len(robots) > 1
    for robot_cfg in robots:
        robot_scene_spec = _resolve_robot_scene_spec(robot_cfg, package_resolver)
        robot_scene_path = _resolve_fragment_path(robot_scene_spec, base_dir, package_resolver)
        fragment = load_scene_config(
            str(robot_scene_path),
            extra_variables={
                'robot_name': robot_cfg['name'],
                'tf_prefix': robot_cfg['tf_prefix'],
            },
            package_resolver=package_resolver,
        )
        fragment['bodies'] = _apply_robot_placement(
            fragment.get('bodies', []) or [], robot_cfg, multi_robot=multi_robot
        )
        _merge_fragment(fragment)

    props_scene = (manifest.get('task_props') or {}).get('scene', '')
    if props_scene:
        props_path = _resolve_fragment_path(props_scene, base_dir, package_resolver)
        _merge_fragment(load_scene_config(str(props_path), package_resolver=package_resolver))

    return composed


def write_composed_scene(scene: Dict[str, Any], environment_name: str) -> Path:
    """Persist a composed Environment scene deterministically to a temp YAML file."""
    COMPOSED_SCENE_DIR.mkdir(parents=True, exist_ok=True)
    serialized = yaml.safe_dump(scene, sort_keys=False)
    digest = hashlib.sha256(serialized.encode('utf-8')).hexdigest()[:12]
    safe_name = ''.join(ch if ch.isalnum() or ch in ('-', '_') else '_' for ch in environment_name)
    output_path = COMPOSED_SCENE_DIR / f'{safe_name}_{digest}.yaml'
    output_path.write_text(serialized, encoding='utf-8')
    return output_path
