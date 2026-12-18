# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Robot IK launch file: the intel_peg differential IK of a robot, without its controllers.

Starts one intel_peg node per joint group that defines a kinematic chain, configured
from the robot contract as robot_control.launch.py does. Deployments that run the
controllers and the IK in separate processes start the IK with this file.

Parameter precedence, lowest first: the node defaults, the robot contract,
params_file, and the node parameter launch arguments declared below.

Launch arguments:
    robot_config_pkg: Package containing the robot configuration.
    robot_config_file: Configuration file name in the config/ directory.
    tf_prefix: Robot TF prefix override.
    is_simulation: True for simulation, False for the real robot.
    use_sim_time: Use the /clock topic; follows is_simulation when empty.
    group: Joint group to start; empty starts every group with a kinematic chain.
    name: Node name, only with a single group.
    params_file: YAML file of node parameters.
    ik_urdf_xacro_args: Space-separated name:=value xacro arguments. When set, the IK
        URDF is rendered from the robot xacro with these arguments over the contract ones.
"""

import importlib.util
import json
import os
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _load_env_to_colliders_helper():
    """Load pure-Python geometry helpers from scripts/env_to_colliders_node.py."""
    share_dir = Path(get_package_share_directory('generic_robot_description'))
    script_path = (
        share_dir.parents[1] / 'lib' / 'generic_robot_description' / 'env_to_colliders_node.py'
    )
    if not script_path.is_file():
        script_path = Path(__file__).resolve().parents[1] / 'scripts' / 'env_to_colliders_node.py'
    spec = importlib.util.spec_from_file_location('generic_robot_ik_env_colliders', script_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _load_helper(file_name: str):
    """Load a helper module from the include/ directory of this package."""
    helper_path = os.path.join(os.path.dirname(__file__), 'include', file_name)
    spec = importlib.util.spec_from_file_location(
        f'generic_robot_description_{file_name[:-3]}', helper_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


contract_config = _load_helper('contract_config.py')
peg_config = _load_helper('intel_peg_config.py')


def _arg(ctx, name: str) -> str:
    """Return the performed value of a launch argument."""
    return LaunchConfiguration(name).perform(ctx).strip()


def _xacro_overrides(text: str) -> dict[str, str]:
    """Parse space-separated name:=value xacro arguments."""
    overrides = {}
    for item in text.split():
        key, separator, value = item.partition(':=')
        if not separator or not key:
            raise ValueError(f'ik_urdf_xacro_args: expected name:=value, got {item!r}')
        overrides[key] = value
    return overrides


def _render_ik_urdf(contract, runtime: dict, arg_context: dict, overrides: str) -> str:
    """Render the IK URDF from the robot xacro and return the file path."""
    import xacro

    mode = 'real' if runtime['enable_real_robot_control'] else 'simulation'
    mappings = {
        'prefix': runtime['tf_prefix'],
        'is_simulation': str(runtime['is_simulation']).lower(),
        **contract_config.description_xacro_args(contract, mode, arg_context),
        **_xacro_overrides(overrides),
    }
    document = xacro.process_file(
        contract_config.description_xacro_path(contract), mappings=mappings,
    ).toprettyxml(indent='  ')
    with tempfile.NamedTemporaryFile(
            'w', prefix=f"{runtime['robot_id']}_ik_", suffix='.urdf', delete=False,
            encoding='utf-8') as output:
        output.write(document)
    return output.name


def _selected_groups(params: dict, group: str, name: str) -> dict:
    """Return the joint groups to start, checking the group and name arguments."""
    groups = peg_config.ik_groups(params.get('ROBOT_JOINT_GROUPS', {}) or {})
    if group:
        if group not in groups:
            raise RuntimeError(
                f"robot_ik: joint group '{group}' has no kinematic chain; "
                f'groups with one: {sorted(groups)}')
        groups = {group: groups[group]}
    if name and len(groups) != 1:
        raise RuntimeError('robot_ik: name needs a single joint group; set group')
    return groups


def launch_setup(ctx):
    """Build the IK node actions of the robot."""
    contract = contract_config.load_contract(
        _arg(ctx, 'robot_config_pkg'), _arg(ctx, 'robot_config_file'))
    params = contract['params']
    runtime = contract_config.resolve_runtime(contract, {
        'tf_prefix': _arg(ctx, 'tf_prefix'),
        'is_simulation': _arg(ctx, 'is_simulation'),
    })
    arg_context = contract_config.context_for_args(
        contract, runtime, contract_config.simulation_config(contract))
    name = _arg(ctx, 'name')
    groups = _selected_groups(params, _arg(ctx, 'group'), name)
    use_sim_time = contract_config.as_bool(
        _arg(ctx, 'use_sim_time') or runtime['is_simulation'])
    xacro_args = _arg(ctx, 'ik_urdf_xacro_args')
    rendered_urdf = (_render_ik_urdf(contract, runtime, arg_context, xacro_args)
                     if xacro_args else '')
    params_file = _arg(ctx, 'params_file')
    file_parameters = peg_config.load_parameters_file(params_file) if params_file else {}
    argument_parameters = peg_config.overrides(
        {key: _arg(ctx, key) for key in peg_config.OVERRIDE_PARAMETERS})
    package_share = get_package_share_directory(contract['package'])

    def prefix(link: str) -> str:
        return contract_config.prefix_link_name(link, runtime['tf_prefix'])

    actions = []
    started_groups = []
    for group_name, group in groups.items():
        node = name or peg_config.node_name(runtime['robot_id'], group_name)
        robot_urdf = rendered_urdf or peg_config.ik_urdf_path(
            contract_config.render_value(group.get('robot_urdf', ''), arg_context),
            package_share, contract_config.robot_type(contract))
        parameters = peg_config.node_parameters(
            params, group_name, group, robot_id=runtime['robot_id'], prefix=prefix,
            robot_urdf=robot_urdf, name=node)
        parameters.update(file_parameters)
        parameters.update(argument_parameters)
        print(f"--| Starting IK node {node} for joint group '{group_name}'")
        actions.append(peg_config.include_node(
            node, peg_config.write_parameters_file(node, parameters), use_sim_time))
        effective_urdf = str(parameters.get('robot_urdf') or robot_urdf)
        effective_base = str(parameters.get('base_frame') or prefix(group['base_link']))
        started_groups.append((group_name, effective_base, f'/{node}', effective_urdf))

    start_colliders = contract_config.as_bool(_arg(ctx, 'start_env_colliders') or 'true')
    cell_cfg = params.get('CELL') or {}
    cell_scene = _arg(ctx, 'cell_scene') or str(cell_cfg.get('scene') or '').strip()
    if start_colliders and cell_scene and started_groups:
        helper = _load_env_to_colliders_helper()
        pos_arg = _arg(ctx, 'robot_pos')
        rot_arg = _arg(ctx, 'robot_rot')
        explicit_pose = bool(pos_arg or rot_arg)
        raw_pos = [float(v.strip()) for v in pos_arg.split(',') if v.strip()] if pos_arg else []
        raw_rot = [float(v.strip()) for v in rot_arg.split(',') if v.strip()] if rot_arg else []
        if explicit_pose:
            spawn_pos = tuple(raw_pos) if len(raw_pos) == 3 else helper.ZERO_POS
            spawn_rot = (
                helper._quat_normalize(raw_rot)
                if len(raw_rot) == 4
                else helper.IDENTITY_QUAT_XYZW
            )
        else:
            try:
                scene_path = helper.resolve_resource_path(cell_scene)
                spawn_pos, spawn_rot = helper.resolve_robot_spawn_pose(
                    scene_path, robot_name=runtime['robot_id']
                )
            except Exception:
                spawn_pos, spawn_rot = helper.ZERO_POS, helper.IDENTITY_QUAT_XYZW

        offsets_arg = _arg(ctx, 'body_z_offsets_json')
        if offsets_arg:
            body_z_offsets_json = offsets_arg
        elif not runtime['is_simulation'] and cell_cfg.get('real_body_z_offsets'):
            body_z_offsets_json = json.dumps(cell_cfg['real_body_z_offsets'])
        else:
            body_z_offsets_json = '{}'
        urdf_pose_cache: dict[str, dict] = {}
        buckets: dict[tuple, dict] = {}
        for group_name, effective_base, service_name, urdf_path in started_groups:
            if urdf_path not in urdf_pose_cache:
                try:
                    root_elem = ET.parse(urdf_path).getroot()  # nosec B314
                    _, urdf_pose_cache[urdf_path] = helper._extract_urdf_link_poses(
                        root_elem, spawn_pos, spawn_rot
                    )
                except Exception:
                    urdf_pose_cache[urdf_path] = {}
            base_pos, base_rot = urdf_pose_cache[urdf_path].get(
                effective_base, (spawn_pos, spawn_rot)
            )
            key = (
                tuple(round(float(v), 6) for v in base_pos),
                tuple(round(float(v), 6) for v in base_rot),
            )
            bucket = buckets.setdefault(key, {
                'pos': [float(v) for v in base_pos],
                'rot': [float(v) for v in base_rot],
                'services': [],
                'first_group': group_name,
            })
            bucket['services'].append(service_name)

        multiple = len(buckets) > 1
        for bucket in buckets.values():
            node_name = (
                f"{runtime['robot_id']}_{bucket['first_group']}_env_colliders"
                if multiple
                else f"{runtime['robot_id']}_env_colliders"
            )
            actions.append(Node(
                package='generic_robot_description',
                executable='env_to_colliders_node.py',
                name=node_name,
                output='screen',
                parameters=[{
                    'env_or_cell_config': cell_scene,
                    'target_services': bucket['services'],
                    'robot_name': runtime['robot_id'],
                    'use_manifest_robot_pose': False,
                    'robot_pos': bucket['pos'],
                    'robot_rot': bucket['rot'],
                    'body_z_offsets_json': ParameterValue(body_z_offsets_json, value_type=str),
                    'use_sim_time': use_sim_time,
                }],
            ))
    return actions


def generate_launch_description():
    """Declare the arguments and the setup function of this launch file."""
    arguments = [
        DeclareLaunchArgument('robot_config_pkg',
                              description='Package containing robot configuration files'),
        DeclareLaunchArgument('robot_config_file', default_value='default_params.yaml',
                              description='Configuration file name (in config/ directory)'),
        DeclareLaunchArgument('tf_prefix', default_value='',
                              description='Robot unique identifier (namespace) followed by _'),
        DeclareLaunchArgument('is_simulation', default_value='',
                              description='True for simulation, False for real robot'),
        DeclareLaunchArgument('use_sim_time', default_value='',
                              description='Use the /clock topic; follows is_simulation if empty'),
        DeclareLaunchArgument('group', default_value='',
                              description='Joint group to start; empty for every IK group'),
        DeclareLaunchArgument('name', default_value='',
                              description='Node name, only with a single group'),
        DeclareLaunchArgument('params_file', default_value='',
                              description='YAML file of node parameters'),
        DeclareLaunchArgument('ik_urdf_xacro_args', default_value='',
                              description='name:=value xacro arguments of the IK URDF'),
        DeclareLaunchArgument('start_env_colliders', default_value='true',
                              description='Start env_to_colliders for CELL.scene / cell_scene'),
        DeclareLaunchArgument(
            'cell_scene', default_value='',
            description='Cell/Environment YAML override (defaults to CELL.scene)',
        ),
        DeclareLaunchArgument('robot_pos', default_value='',
                              description='Optional robot base position "x,y,z" override'),
        DeclareLaunchArgument('robot_rot', default_value='',
                              description='Optional robot base quaternion "x,y,z,w" override'),
        DeclareLaunchArgument('body_z_offsets_json', default_value='',
                              description='Optional JSON map of body_name -> Z offset (m)'),
    ]
    arguments += [
        DeclareLaunchArgument(key, default_value='', description=f'Node parameter {key}')
        for key in peg_config.OVERRIDE_PARAMETERS
    ]
    return LaunchDescription(arguments + [OpaqueFunction(function=launch_setup)])
