# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Launch a modular RPP Environment: Cell + Robot(s) + Task Props + optional Task."""

import importlib.util
import json
import math
import os
from pathlib import Path
import subprocess
from typing import Any, Dict, List, Sequence, Tuple
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_directory as FindPackageShare
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from physics_sim_scene.scene_config import resolve_scene_path


def _load_local_helper(module_name: str, filename: str):
    """Load a sibling helper module from launch/include/."""
    helper_path = Path(__file__).parent / 'include' / filename
    spec = importlib.util.spec_from_file_location(module_name, str(helper_path))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


contract_config = _load_local_helper(
    'generic_robot_description_contract_config', 'contract_config.py'
)
environment_config = _load_local_helper(
    'generic_robot_description_environment_config', 'environment_config.py'
)
peg_config = _load_local_helper(
    'generic_robot_description_intel_peg_config', 'intel_peg_config.py'
)

SIMULATION_STATE_FIELDS = {
    'excluded_objects': [''],
    'static_objects': [''],
    'default_collision_radius': 0.05,
    'service_timeout': 2.0,
}


def _arg(ctx, name: str) -> str:
    """Return a launch argument value as a stripped string."""
    return LaunchConfiguration(name).perform(ctx).strip()


def _infer_base_link(contract: Dict[str, Any], robot_cfg: Dict[str, Any]) -> str:
    """Resolve the robot base_link frame for static TF publication."""
    if robot_cfg.get('base_link'):
        return robot_cfg['base_link']
    groups = contract['params'].get('ROBOT_JOINT_GROUPS', {}) or {}
    for group in groups.values():
        if isinstance(group, dict) and group.get('base_link'):
            return str(group['base_link'])
    return 'base_link'


def _xacro_argv(
    contract: Dict[str, Any],
    runtime: Dict[str, Any],
    arg_context: Dict[str, str],
    sim_prefix: str,
) -> List[str]:
    """Build the xacro argument vector for one simulated robot instance."""
    argv = [
        'xacro',
        contract_config.description_xacro_path(contract),
        f"robot_name:={runtime['robot_id']}",
    ]
    if runtime['tf_prefix']:
        argv.append(f"prefix:={runtime['tf_prefix']}")
        argv.append(f"link_prefix:={runtime['tf_prefix']}")
    if sim_prefix:
        argv.append(f'sim_prefix:={sim_prefix}')
    argv.extend([
        'is_simulation:=true',
        'ros2_control_real:=false',
        'generate_ros2_control_tag:=true',
    ])
    for key, value in contract_config.description_xacro_args(
        contract, 'simulation', arg_context
    ).items():
        argv.append(f'{key}:={value}')
    return argv


def _strip_world_root_and_find_root_link(
    urdf_xml: str,
    fallback_base: str,
) -> Tuple[str, str]:
    """Strip any static 'world' mount from URDF XML and return (xml, root_link)."""
    root = ET.fromstring(urdf_xml)  # nosec B314
    world_links = [
        elem for elem in root.findall('link') if elem.attrib.get('name') == 'world'
    ]
    world_children: List[str] = []
    if world_links:
        for joint in list(root.findall('joint')):
            parent = joint.find('parent')
            child = joint.find('child')
            if parent is not None and parent.attrib.get('link') == 'world':
                if child is not None and child.attrib.get('link'):
                    world_children.append(child.attrib['link'])
                root.remove(joint)
        for link in world_links:
            root.remove(link)
        root_link = world_children[0] if world_children else fallback_base
        return ET.tostring(root, encoding='unicode'), root_link

    child_links = {
        joint.find('child').attrib['link']
        for joint in root.findall('joint')
        if joint.find('child') is not None and 'link' in joint.find('child').attrib
    }
    for link in root.findall('link'):
        name = link.attrib.get('name', '')
        if name and name not in child_links:
            return urdf_xml, name
    return urdf_xml, fallback_base


def _rpy_to_quat_xyzw(roll: float, pitch: float, yaw: float) -> Tuple[float, float, float, float]:
    """Convert intrinsic XYZ (roll, pitch, yaw) radians to quaternion (x, y, z, w)."""
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def _quat_mul_xyzw(
    q1: Sequence[float],
    q2: Sequence[float],
) -> Tuple[float, float, float, float]:
    """Multiply two (x, y, z, w) quaternions."""
    x1, y1, z1, w1 = (float(q1[0]), float(q1[1]), float(q1[2]), float(q1[3]))
    x2, y2, z2, w2 = (float(q2[0]), float(q2[1]), float(q2[2]), float(q2[3]))
    return (
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    )


def _quat_rotate_vec(
    quat_xyzw: Sequence[float],
    vec: Sequence[float],
) -> Tuple[float, float, float]:
    """Rotate 3-vector vec by unit quaternion (x, y, z, w)."""
    qx, qy, qz, qw = (
        float(quat_xyzw[0]), float(quat_xyzw[1]), float(quat_xyzw[2]), float(quat_xyzw[3])
    )
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm > 0.0:
        qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
    vx, vy, vz = float(vec[0]), float(vec[1]), float(vec[2])
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    return (
        vx + qw * tx + (qy * tz - qz * ty),
        vy + qw * ty + (qz * tx - qx * tz),
        vz + qw * tz + (qx * ty - qy * tx),
    )


def _compute_root_link_pose(
    urdf_xml: str,
    root_link: str,
    com_pos: Sequence[float],
    com_rot_xyzw: Sequence[float],
) -> Tuple[Tuple[float, float, float], Tuple[float, float, float, float]]:
    """Derive world->root_link pose from physics_sim's world->root_COM pose."""
    root = ET.fromstring(urdf_xml)  # nosec B314
    inertial_xyz = (0.0, 0.0, 0.0)
    inertial_rpy = (0.0, 0.0, 0.0)
    for link in root.findall('link'):
        if link.attrib.get('name') != root_link:
            continue
        inertial = link.find('inertial')
        if inertial is not None:
            origin = inertial.find('origin')
            if origin is not None:
                if origin.attrib.get('xyz'):
                    parts = [float(v) for v in origin.attrib['xyz'].split()]
                    if len(parts) == 3:
                        inertial_xyz = (parts[0], parts[1], parts[2])
                if origin.attrib.get('rpy'):
                    parts = [float(v) for v in origin.attrib['rpy'].split()]
                    if len(parts) == 3:
                        inertial_rpy = (parts[0], parts[1], parts[2])
        break

    q_com_in_link = _rpy_to_quat_xyzw(*inertial_rpy)
    q_link_in_com = (
        -q_com_in_link[0],
        -q_com_in_link[1],
        -q_com_in_link[2],
        q_com_in_link[3],
    )
    link_rot = _quat_mul_xyzw(com_rot_xyzw, q_link_in_com)
    rot_offset = _quat_rotate_vec(link_rot, inertial_xyz)
    link_pos = (
        float(com_pos[0]) - rot_offset[0],
        float(com_pos[1]) - rot_offset[1],
        float(com_pos[2]) - rot_offset[2],
    )
    return link_pos, link_rot


def _compute_link_pose_in_world(
    urdf_xml: str,
    root_link: str,
    root_pos: Sequence[float],
    root_rot_xyzw: Sequence[float],
    target_link: str,
) -> Tuple[Tuple[float, float, float], Tuple[float, float, float, float]]:
    """Return world pose of target_link reachable via fixed joints from root_link."""
    base_pose = (
        (float(root_pos[0]), float(root_pos[1]), float(root_pos[2])),
        (
            float(root_rot_xyzw[0]),
            float(root_rot_xyzw[1]),
            float(root_rot_xyzw[2]),
            float(root_rot_xyzw[3]),
        ),
    )
    if not target_link or target_link == root_link:
        return base_pose

    root = ET.fromstring(urdf_xml)  # nosec B314
    children: Dict[str, List[Tuple[str, Tuple[float, ...], Tuple[float, ...]]]] = {}
    for joint in root.findall('joint'):
        if joint.attrib.get('type', 'fixed') != 'fixed':
            continue
        parent_el = joint.find('parent')
        child_el = joint.find('child')
        if parent_el is None or child_el is None:
            continue
        p_name = parent_el.attrib.get('link', '')
        c_name = child_el.attrib.get('link', '')
        if not p_name or not c_name:
            continue
        j_xyz = (0.0, 0.0, 0.0)
        j_rpy = (0.0, 0.0, 0.0)
        origin = joint.find('origin')
        if origin is not None:
            if origin.attrib.get('xyz'):
                parts = [float(v) for v in origin.attrib['xyz'].split()]
                if len(parts) == 3:
                    j_xyz = (parts[0], parts[1], parts[2])
            if origin.attrib.get('rpy'):
                parts = [float(v) for v in origin.attrib['rpy'].split()]
                if len(parts) == 3:
                    j_rpy = (parts[0], parts[1], parts[2])
        children.setdefault(p_name, []).append((c_name, j_xyz, _rpy_to_quat_xyzw(*j_rpy)))

    poses = {root_link: base_pose}
    stack = [root_link]
    while stack:
        current = stack.pop()
        cur_pos, cur_rot = poses[current]
        for child_name, j_xyz, j_rot in children.get(current, []):
            if child_name in poses:
                continue
            rot_xyz = _quat_rotate_vec(cur_rot, j_xyz)
            child_pose = (
                (
                    cur_pos[0] + rot_xyz[0],
                    cur_pos[1] + rot_xyz[1],
                    cur_pos[2] + rot_xyz[2],
                ),
                _quat_mul_xyzw(cur_rot, j_rot),
            )
            if child_name == target_link:
                return child_pose
            poses[child_name] = child_pose
            stack.append(child_name)
    return base_pose


def _robot_output_stem(
    contract: Dict[str, Any],
    robot_cfg: Dict[str, Any],
    robot_count: int,
) -> str:
    """Return a unique URDF filename stem for one robot instance."""
    robot_type = contract_config.robot_type(contract)
    default_id = contract_config.resolve_runtime(contract, {})['robot_id']
    if robot_count > 1 or robot_cfg['name'] != default_id:
        return f"{robot_cfg['name']}_{robot_type}"
    return robot_type


def _build_robot_actions(
    robot_cfg: Dict[str, Any],
    output_stem: str,
    sim_cfg: Dict[str, Any],
    scene_path: Path,
    start_control: bool,
    force_regenerate: str,
    generic_share: str,
) -> List[Any]:
    """Build URDF generation, state publisher, static TF, and control actions for one robot."""
    actions: List[Any] = []
    contract = contract_config.load_contract(robot_cfg['config_pkg'], robot_cfg['config_file'])
    runtime = contract_config.resolve_runtime(contract, {
        'robot_id': robot_cfg['name'],
        'tf_prefix': robot_cfg['tf_prefix'],
        'is_simulation': 'true',
        'show_gui': str(sim_cfg['show_gui']).lower(),
        'debug_gui': str(sim_cfg['debug_gui']).lower(),
    })
    sim_prefix = sim_cfg['prefix']
    simulation = contract_config.apply_sim_prefix(
        contract_config.simulation_config(contract), sim_prefix
    )
    arg_context = contract_config.context_for_args(contract, runtime, simulation)
    robot_id = runtime['robot_id']
    sim_urdf_path = os.path.join(
        FindPackageShare(robot_cfg['config_pkg']), 'urdf', f'{output_stem}_sim.urdf'
    )

    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(generic_share, 'launch', 'include',
                         'generate_robot_descriptions.launch.py')
        ),
        launch_arguments={
            'robot_config_pkg': robot_cfg['config_pkg'],
            'robot_config_file': robot_cfg['config_file'],
            'robot_id': robot_id,
            'output_stem': output_stem,
            'strip_world_root': 'true',
            'tf_prefix': runtime['tf_prefix'],
            'sim_prefix': sim_prefix,
            'is_simulation': 'true',
            'use_fake_hardware': 'false',
            'force_regenerate': force_regenerate,
        }.items(),
    ))

    raw_urdf = subprocess.check_output(
        _xacro_argv(contract, runtime, arg_context, sim_prefix),
        text=True,
    )
    fallback_base = contract_config.prefix_link_name(
        _infer_base_link(contract, robot_cfg), runtime['tf_prefix']
    )
    robot_description_xml, root_link = _strip_world_root_and_find_root_link(
        raw_urdf, fallback_base
    )

    actions.append(Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace=robot_id,
        name='robot_state_publisher',
        output='both',
        parameters=[{
            'robot_description': ParameterValue(robot_description_xml, value_type=str),
            'publish_frequency': float(contract['params']['ROBOT_STATE_PUB_FREQ']),
            'use_sim_time': True,
        }],
        remappings=[
            ('/joint_states', f'/{robot_id}/joint_states'),
            ('/robot_description', f'/{robot_id}/robot_description_unprefixed'),
        ],
    ))

    if robot_cfg['fixed']:
        pos, rot = _compute_root_link_pose(
            robot_description_xml, root_link, robot_cfg['pos'], robot_cfg['rot']
        )
        actions.append(Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name=f'{robot_id}_base_mount_tf',
            output='screen',
            arguments=[
                '--x', str(pos[0]), '--y', str(pos[1]), '--z', str(pos[2]),
                '--qx', str(rot[0]), '--qy', str(rot[1]),
                '--qz', str(rot[2]), '--qw', str(rot[3]),
                '--frame-id', 'world',
                '--child-frame-id', root_link,
            ],
        ))

    if start_control:
        if not robot_cfg['fixed']:
            raise ValueError(
                f"Robot '{robot_id}' has fixed=false with start_control=true, which is not "
                'supported because simulation_to_colliders_node assumes a static reference '
                'base. Set fixed: true or launch with start_control:=false.'
            )
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(generic_share, 'launch', 'robot_control.launch.py')
            ),
            launch_arguments={
                'robot_config_pkg': robot_cfg['config_pkg'],
                'robot_config_file': robot_cfg['config_file'],
                'robot_id': robot_id,
                'robot_urdf_sim': sim_urdf_path,
                'robot_description_content': robot_description_xml,
                'tf_prefix': runtime['tf_prefix'],
                'is_simulation': 'true',
                'sim_prefix': sim_prefix,
                'start_control_controllers': 'true',
            }.items(),
        ))
        ik_groups = peg_config.ik_groups(
            contract['params'].get('ROBOT_JOINT_GROUPS', {}) or {}
        )
        mount_pos, mount_rot = _compute_root_link_pose(
            robot_description_xml, root_link, robot_cfg['pos'], robot_cfg['rot']
        )
        for group_name, group in ik_groups.items():
            ik_node = peg_config.node_name(robot_id, group_name)
            group_base = contract_config.prefix_link_name(
                group['base_link'], runtime['tf_prefix']
            )
            group_pos, group_rot = _compute_link_pose_in_world(
                robot_description_xml, root_link, mount_pos, mount_rot, group_base
            )
            actions.append(Node(
                package='generic_robot_description',
                executable='env_to_colliders_node.py',
                name=f'{robot_id}_{group_name}_env_colliders',
                output='screen',
                parameters=[{
                    'env_or_cell_config': str(scene_path),
                    'target_services': [f'/{ik_node}'],
                    'robot_pos': [float(v) for v in group_pos],
                    'robot_rot': [float(v) for v in group_rot],
                    'use_sim_time': True,
                }],
            ))
    else:
        group_names = list((contract['params'].get('ROBOT_JOINT_GROUPS') or {}).keys())
        source_topics = [
            f'/{sim_prefix}/{robot_id}/{group}/joint_states'.replace('//', '/')
            for group in group_names
        ]
        if source_topics:
            actions.append(Node(
                package='joint_state_publisher',
                executable='joint_state_publisher',
                namespace=robot_id,
                name='sim_joint_state_aggregator',
                output='screen',
                parameters=[{
                    'source_list': source_topics,
                    'use_sim_time': True,
                }],
            ))

    return actions


def _scene_has_cameras(scene: Dict[str, Any]) -> bool:
    """Return True if any body in the composed scene declares a camera sensor."""
    for body in scene.get('bodies', []) or []:
        for sensor in body.get('sensors', []) or []:
            if sensor.get('type') == 'camera':
                return True
    return False


def _build_cell_camera_tf_actions(scene: Dict[str, Any]) -> List[Any]:
    """Publish world mount and fixed-joint TFs for standalone Cell camera bodies."""
    actions: List[Any] = []
    for body in scene.get('bodies', []) or []:
        if body.get('agent', False) or not body.get('fixed', False):
            continue
        if body.get('frame_prefix'):
            continue
        sensors = body.get('sensors', []) or []
        if not any(sensor.get('type') == 'camera' for sensor in sensors):
            continue
        urdf_spec = str(body.get('urdf', '') or '').strip()
        if not urdf_spec:
            continue
        urdf_path = resolve_scene_path(urdf_spec)
        if not urdf_path.is_file():
            continue
        raw_xml = urdf_path.read_text(encoding='utf-8')
        body_name = str(body.get('name', 'camera'))
        stripped_xml, root_link = _strip_world_root_and_find_root_link(
            raw_xml, f'{body_name}_base_link'
        )
        pos, rot = _compute_root_link_pose(
            stripped_xml,
            root_link,
            body.get('pos', [0.0, 0.0, 0.0]),
            body.get('rot', [0.0, 0.0, 0.0, 1.0]),
        )
        actions.append(Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name=f'{body_name}_mount_tf',
            output='screen',
            arguments=[
                '--x', str(pos[0]), '--y', str(pos[1]), '--z', str(pos[2]),
                '--qx', str(rot[0]), '--qy', str(rot[1]),
                '--qz', str(rot[2]), '--qw', str(rot[3]),
                '--frame-id', 'world',
                '--child-frame-id', root_link,
            ],
        ))
        actions.append(Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace=body_name,
            name='camera_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': ParameterValue(stripped_xml, value_type=str),
                'use_sim_time': True,
            }],
        ))
    return actions


def launch_setup(ctx):
    """Compose the Environment and return all ROS 2 launch actions."""
    overrides: Dict[str, Any] = {
        'cell_scene': _arg(ctx, 'cell'),
        'task_props_scene': _arg(ctx, 'task_props'),
        'robot_config_pkg': _arg(ctx, 'robot_config_pkg'),
        'robot_config_file': _arg(ctx, 'robot_config_file'),
        'robot_name': _arg(ctx, 'robot_name'),
        'task_plugin': _arg(ctx, 'task_plugin'),
        'engine': _arg(ctx, 'engine'),
        'prefix': _arg(ctx, 'sim_prefix'),
    }
    if _arg(ctx, 'robot_pos'):
        overrides['robot_pos'] = environment_config.parse_vector_override(
            _arg(ctx, 'robot_pos'), 3, 'robot_pos'
        )
    if _arg(ctx, 'robot_rot'):
        overrides['robot_rot'] = environment_config.parse_vector_override(
            _arg(ctx, 'robot_rot'), 4, 'robot_rot'
        )
    if _arg(ctx, 'robot_fixed'):
        overrides['robot_fixed'] = contract_config.as_bool(_arg(ctx, 'robot_fixed'), True)
    for flag in ('show_gui', 'debug_gui', 'paused'):
        if _arg(ctx, flag):
            overrides[flag] = contract_config.as_bool(_arg(ctx, flag), False)

    manifest = environment_config.load_environment_manifest(
        env_file=_arg(ctx, 'env_config'),
        overrides=overrides,
    )
    scene = environment_config.compose_environment_scene(manifest)

    robot_stems: Dict[str, str] = {}
    robot_count = len(manifest['robots'])
    for robot_cfg in manifest['robots']:
        contract = contract_config.load_contract(
            robot_cfg['config_pkg'], robot_cfg['config_file']
        )
        stem = _robot_output_stem(contract, robot_cfg, robot_count)
        robot_stems[robot_cfg['name']] = stem
        for body in scene.get('bodies', []) or []:
            if body.get('name') == robot_cfg['name'] and body.get('agent', False):
                body['urdf'] = f"{robot_cfg['config_pkg']}/urdf/{stem}_sim.urdf"
                # Robot URDFs expanded by xacro already carry tf_prefix on every link;
                # clear frame_prefix so PhysicsSimulationROS.StatePublisher does not
                # double-prefix mobile robot root TFs.
                if robot_cfg['tf_prefix']:
                    body['frame_prefix'] = ''
                if robot_cfg['fixed']:
                    custom_opts = dict(body.get('custom_options', {}) or {})
                    custom_opts['publish_root_tf'] = False
                    body['custom_options'] = custom_opts
                break

    scene_path = environment_config.write_composed_scene(scene, manifest['name'])
    sim_cfg = manifest['simulation']
    sim_prefix = sim_cfg['prefix']
    generic_share = FindPackageShare('generic_robot_description')

    print(f"\n=== RPP Environment: {manifest['name']} ===")
    print(f"--| Engine: {sim_cfg['engine']}")
    print(f'--| Composed scene: {scene_path}')
    print(f"--| Robots: {[r['name'] for r in manifest['robots']]}")

    actions: List[Any] = []
    start_control = contract_config.as_bool(_arg(ctx, 'start_control'), True)
    force_regenerate = _arg(ctx, 'force_regenerate') or 'false'

    for robot_cfg in manifest['robots']:
        actions.extend(_build_robot_actions(
            robot_cfg,
            robot_stems[robot_cfg['name']],
            sim_cfg,
            scene_path,
            start_control,
            force_regenerate,
            generic_share,
        ))

    actions.extend(_build_cell_camera_tf_actions(scene))

    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(FindPackageShare('physics_sim'), 'launch',
                         'ros_physics_engine.launch.py')
        ),
        launch_arguments={
            'sim_prefix': sim_prefix,
            'paused': str(sim_cfg['paused']).lower(),
            'gui': str(sim_cfg['debug_gui']).lower(),
            'timestep': str(sim_cfg['timestep']),
            'n_substeps': str(sim_cfg['substeps']),
            'physics_engine': sim_cfg['engine'],
            'sim_config_file': str(scene_path),
        }.items(),
    ))

    enable_render = _arg(ctx, 'enable_render_engine') or 'auto'
    wants_render = (
        enable_render.lower() == 'true'
        or (enable_render.lower() == 'auto' and (_scene_has_cameras(scene) or sim_cfg['show_gui']))
    )
    if wants_render:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(FindPackageShare('physics_sim_view'), 'launch',
                             'render_engine.launch.py')
            ),
            launch_arguments={
                'config_file': str(scene_path),
                'simulation_state_topic': f'/{sim_prefix}/simulation_state'.replace('//', '/'),
                'show_gui': str(sim_cfg['show_gui']).lower(),
                'use_sim_time': 'true',
            }.items(),
        ))

    task_cfg = manifest.get('task') or {}
    if task_cfg.get('plugin') and contract_config.as_bool(_arg(ctx, 'start_task_runner'), True):
        default_robot = manifest['robots'][0]['name'] if manifest['robots'] else ''
        actions.append(Node(
            package=task_cfg.get('runner_pkg', environment_config.DEFAULT_TASK_RUNNER_PKG),
            executable=task_cfg.get('runner_exec', environment_config.DEFAULT_TASK_RUNNER_EXEC),
            name='rpp_task_runner',
            output='screen',
            parameters=[{
                'task_plugin': task_cfg['plugin'],
                'task_params_json': ParameterValue(
                    json.dumps(task_cfg.get('params', {}) or {}),
                    value_type=str,
                ),
                'sim_prefix': sim_prefix,
                'robot_name': str(task_cfg.get('robot_name', default_robot)),
            }],
        ))

    return actions


def generate_launch_description() -> LaunchDescription:
    """Declare launch arguments for environment-level simulation bringup."""
    args = [
        DeclareLaunchArgument('env_config', default_value='',
                              description='Environment manifest YAML path or <pkg>/... spec'),
        DeclareLaunchArgument('cell', default_value='',
                              description='Optional Cell scene YAML override'),
        DeclareLaunchArgument('task_props', default_value='',
                              description='Optional Task Props scene YAML override'),
        DeclareLaunchArgument('robot_config_pkg', default_value='',
                              description='Optional single-robot config package override'),
        DeclareLaunchArgument('robot_config_file', default_value='default_params.yaml',
                              description='Robot contract config filename'),
        DeclareLaunchArgument('robot_name', default_value='',
                              description='Optional single-robot instance name override'),
        DeclareLaunchArgument('robot_pos', default_value='',
                              description='Optional robot base position "x,y,z" override'),
        DeclareLaunchArgument('robot_rot', default_value='',
                              description='Optional robot base quaternion "x,y,z,w" override'),
        DeclareLaunchArgument('robot_fixed', default_value='',
                              description='Optional robot fixed base flag (true|false)'),
        DeclareLaunchArgument('task_plugin', default_value='',
                              description='Optional Task Python plugin "module:Class" override'),
        DeclareLaunchArgument('engine', default_value='',
                              description='Physics engine override (mujoco|pybullet)'),
        DeclareLaunchArgument('sim_prefix', default_value='',
                              description='Simulation transport prefix override'),
        DeclareLaunchArgument('show_gui', default_value='',
                              description='Open the SAPIEN viewer window (true|false)'),
        DeclareLaunchArgument('debug_gui', default_value='',
                              description='Open the physics engine debug window (true|false)'),
        DeclareLaunchArgument('paused', default_value='',
                              description='Start simulation paused (true|false)'),
        DeclareLaunchArgument('enable_render_engine', default_value='auto',
                              description='Render engine mode: auto, true, or false'),
        DeclareLaunchArgument('start_control', default_value='true',
                              description='Start per-robot ros2_control and intel_peg stacks'),
        DeclareLaunchArgument('start_task_runner', default_value='true',
                              description='Start rpp_task_runner when a Task is configured'),
        DeclareLaunchArgument('force_regenerate', default_value='false',
                              description='Force regeneration of simulation URDF files'),
    ]

    env_actions = []
    ros_discovery_server = os.environ.get('ROS_DISCOVERY_SERVER', '')
    if ros_discovery_server:
        env_actions.append(SetEnvironmentVariable('ROS_DISCOVERY_SERVER', ros_discovery_server))
    fastrtps_profiles = os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE', '')
    if fastrtps_profiles:
        env_actions.append(
            SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', fastrtps_profiles)
        )

    ld = LaunchDescription(env_actions + args)
    ld.add_action(OpaqueFunction(function=launch_setup))
    return ld
