#!/usr/bin/env python3
# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Simulator-free ROS 2 node publishing static Cell colliders to intel_peg.

Reads static (fixed, non-agent) bodies directly from a Cell scene YAML,
Environment manifest YAML, or legacy scene YAML, extracts URDF primitive
collision shapes (box, sphere, cylinder) across fixed-joint chains, transforms
them into each target IK node's base frame, and registers them via
policy_execution_guardrails_msgs/srv/AddCollisionConstraint.

Works identically on real hardware and in simulation with zero physics_sim
dependencies. Re-registers automatically whenever an IK node restarts and
publishes an optional rate-limited MarkerArray for RViz when subscribed.
"""

from dataclasses import dataclass
import json
import math
from pathlib import Path
import time
from typing import Any, Callable, Dict, List, Optional, Sequence, Set, Tuple
from xml.etree import ElementTree as ET

import yaml

DEFAULT_SYNC_RATE_HZ = 2.0
DEFAULT_MARKER_RATE_HZ = 1.0
REQUEST_TIMEOUT_S = 5.0
DEFAULT_MARKER_TOPIC = '/cell/markers'
DEFAULT_MARKER_FRAME = 'world'
DEFAULT_MARKER_RGBA = (0.55, 0.65, 0.75, 0.45)
SUPPORTED_PRIMITIVES = ('box', 'sphere', 'cylinder')
IDENTITY_QUAT_XYZW = (0.0, 0.0, 0.0, 1.0)
ZERO_POS = (0.0, 0.0, 0.0)
PoseTuple = Tuple[Tuple[float, float, float], Tuple[float, float, float, float]]


@dataclass(frozen=True)
class ColliderSpec:
    """One primitive collision obstacle ready for PEG and RViz markers."""

    name: str
    shape_type: str
    position: Tuple[float, float, float]
    orientation_xyzw: Tuple[float, float, float, float]
    world_pos: Tuple[float, float, float]
    world_rot_xyzw: Tuple[float, float, float, float]
    half_extents: Optional[Tuple[float, float, float]] = None
    radius: Optional[float] = None
    length: Optional[float] = None


def _rpy_to_quat_xyzw(
    roll: float, pitch: float, yaw: float
) -> Tuple[float, float, float, float]:
    """Convert intrinsic XYZ Euler angles (rad) to quaternion (x, y, z, w)."""
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def _quat_normalize(
    quat: Sequence[float],
) -> Tuple[float, float, float, float]:
    """Normalize a quaternion (x, y, z, w), falling back to identity."""
    x, y, z, w = (float(quat[0]), float(quat[1]), float(quat[2]), float(quat[3]))
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 0.0:
        return IDENTITY_QUAT_XYZW
    return (x / norm, y / norm, z / norm, w / norm)


def _quat_conjugate(
    quat: Sequence[float],
) -> Tuple[float, float, float, float]:
    """Return inverse of a unit quaternion (x, y, z, w)."""
    x, y, z, w = _quat_normalize(quat)
    return (-x, -y, -z, w)


def _quat_multiply(
    q1: Sequence[float],
    q2: Sequence[float],
) -> Tuple[float, float, float, float]:
    """Multiply two (x, y, z, w) quaternions."""
    x1, y1, z1, w1 = _quat_normalize(q1)
    x2, y2, z2, w2 = _quat_normalize(q2)
    return _quat_normalize((
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    ))


def _quat_rotate_vec(
    quat: Sequence[float],
    vec: Sequence[float],
) -> Tuple[float, float, float]:
    """Rotate 3-vector vec by quaternion (x, y, z, w)."""
    qx, qy, qz, qw = _quat_normalize(quat)
    vx, vy, vz = float(vec[0]), float(vec[1]), float(vec[2])
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    return (
        vx + qw * tx + (qy * tz - qz * ty),
        vy + qw * ty + (qz * tx - qx * tz),
        vz + qw * tz + (qx * ty - qy * tx),
    )


def _pose_compose(
    pos_a: Sequence[float],
    quat_a: Sequence[float],
    pos_b: Sequence[float],
    quat_b: Sequence[float],
) -> Tuple[Tuple[float, float, float], Tuple[float, float, float, float]]:
    """Compose rigid transform T_a * T_b."""
    rotated = _quat_rotate_vec(quat_a, pos_b)
    pos = (
        float(pos_a[0]) + rotated[0],
        float(pos_a[1]) + rotated[1],
        float(pos_a[2]) + rotated[2],
    )
    return pos, _quat_multiply(quat_a, quat_b)


def _pose_invert(
    pos: Sequence[float],
    quat: Sequence[float],
) -> Tuple[Tuple[float, float, float], Tuple[float, float, float, float]]:
    """Invert rigid transform (pos, quat_xyzw)."""
    inv_q = _quat_conjugate(quat)
    neg_p = (-float(pos[0]), -float(pos[1]), -float(pos[2]))
    return _quat_rotate_vec(inv_q, neg_p), inv_q


def _parse_origin(
    origin_elem: Optional[ET.Element],
) -> Tuple[Tuple[float, float, float], Tuple[float, float, float, float]]:
    """Parse a URDF <origin xyz=... rpy=.../> element into (pos, quat_xyzw)."""
    xyz = ZERO_POS
    rpy = ZERO_POS
    if origin_elem is not None:
        if origin_elem.attrib.get('xyz'):
            parts = [float(v) for v in origin_elem.attrib['xyz'].split()]
            if len(parts) == 3:
                xyz = (parts[0], parts[1], parts[2])
        if origin_elem.attrib.get('rpy'):
            parts = [float(v) for v in origin_elem.attrib['rpy'].split()]
            if len(parts) == 3:
                rpy = (parts[0], parts[1], parts[2])
    return xyz, _rpy_to_quat_xyzw(*rpy)


def _default_package_resolver(package_name: str) -> str:
    """Resolve a ROS 2 package share directory via ament_index_python."""
    from ament_index_python.packages import get_package_share_directory
    return get_package_share_directory(package_name)


def resolve_resource_path(
    spec: str,
    base_dir: Optional[Path] = None,
    package_resolver: Optional[Callable[[str], str]] = None,
) -> Path:
    """Resolve absolute, package://, <pkg>/<rel>, or relative resource paths."""
    raw = str(spec).strip()
    if not raw:
        raise ValueError('Empty resource path')
    resolver = package_resolver or _default_package_resolver

    if raw.startswith('package://'):
        remainder = raw[len('package://'):]
        pkg, _, rel = remainder.partition('/')
        if not pkg or not rel:
            raise ValueError(f"Malformed package:// URI: '{raw}'")
        return Path(resolver(pkg)) / rel

    candidate = Path(raw)
    if candidate.is_absolute():
        return candidate

    if base_dir is not None:
        rel_candidate = (base_dir / raw).resolve()
        if rel_candidate.is_file():
            return rel_candidate

    if '/' in raw:
        pkg, _, rel = raw.partition('/')
        try:
            pkg_candidate = Path(resolver(pkg)) / rel
            if pkg_candidate.is_file():
                return pkg_candidate
        except Exception:
            pass

    if base_dir is not None:
        return (base_dir / raw).resolve()
    return candidate.resolve()


def _load_scene_bodies_recursive(
    scene_path: Path,
    package_resolver: Optional[Callable[[str], str]],
    visited: Set[Path],
) -> List[Dict[str, Any]]:
    """Load bodies from a scene YAML, expanding nested include/includes."""
    canonical = scene_path.resolve()
    if canonical in visited:
        raise ValueError(f'Circular scene include detected: {canonical}')
    visited.add(canonical)
    try:
        raw = yaml.safe_load(canonical.read_text(encoding='utf-8')) or {}
        if not isinstance(raw, dict):
            raise ValueError(f'Scene YAML must be a mapping: {canonical}')

        bodies: List[Dict[str, Any]] = []
        includes = raw.get('include') or raw.get('includes') or []
        if isinstance(includes, str):
            includes = [includes]
        for inc in includes:
            inc_path = resolve_resource_path(
                str(inc), base_dir=canonical.parent, package_resolver=package_resolver
            )
            bodies.extend(
                _load_scene_bodies_recursive(inc_path, package_resolver, visited)
            )
        for body in raw.get('bodies', []) or []:
            if isinstance(body, dict):
                file_robot_name = str(raw.get('robot_name', '') or '').strip()
                if file_robot_name and '_file_robot_name' not in body:
                    enriched = dict(body)
                    enriched['_file_robot_name'] = file_robot_name
                    bodies.append(enriched)
                else:
                    bodies.append(body)
        return bodies
    finally:
        visited.discard(canonical)


def load_cell_bodies(
    config_spec: str,
    include_task_props: bool = False,
    robot_name: str = '',
    package_resolver: Optional[Callable[[str], str]] = None,
) -> Tuple[List[Dict[str, Any]], Optional[PoseTuple]]:
    """Load static non-agent bodies from a Cell scene or Environment manifest.

    Returns:
        Tuple of (fixed_non_agent_bodies, optional_robot_pose_from_manifest).
    """
    config_path = resolve_resource_path(config_spec, package_resolver=package_resolver)
    if not config_path.is_file():
        raise FileNotFoundError(f"Config '{config_spec}' not found ({config_path})")
    raw = yaml.safe_load(config_path.read_text(encoding='utf-8')) or {}
    if not isinstance(raw, dict):
        raise ValueError(f'Config YAML must be a mapping: {config_path}')

    manifest_robot_pose = None
    all_bodies: List[Dict[str, Any]] = []

    is_env_manifest = 'cell' in raw or 'robots' in raw or 'task_props' in raw
    if is_env_manifest:
        cell_scene = ((raw.get('cell') or {}).get('scene') or '').strip()
        if cell_scene:
            cell_path = resolve_resource_path(
                cell_scene, base_dir=config_path.parent, package_resolver=package_resolver
            )
            all_bodies.extend(
                _load_scene_bodies_recursive(cell_path, package_resolver, set())
            )
        if include_task_props:
            props_scene = ((raw.get('task_props') or {}).get('scene') or '').strip()
            if props_scene:
                props_path = resolve_resource_path(
                    props_scene, base_dir=config_path.parent, package_resolver=package_resolver
                )
                all_bodies.extend(
                    _load_scene_bodies_recursive(props_path, package_resolver, set())
                )
        robots = raw.get('robots') or []
        chosen = None
        if robot_name:
            chosen = next((r for r in robots if r.get('name') == robot_name), None)
        elif len(robots) == 1:
            chosen = robots[0]
        if isinstance(chosen, dict):
            pos_raw = chosen.get('pos', ZERO_POS)
            rot_raw = chosen.get('rot', IDENTITY_QUAT_XYZW)
            manifest_robot_pose = (
                (float(pos_raw[0]), float(pos_raw[1]), float(pos_raw[2])),
                _quat_normalize(rot_raw),
            )
    else:
        all_bodies = _load_scene_bodies_recursive(config_path, package_resolver, set())

    static_bodies = [
        body for body in all_bodies
        if bool(body.get('fixed', False)) and not bool(body.get('agent', False))
    ]
    return static_bodies, manifest_robot_pose


def _find_scene_agent_body(
    config_path: Path,
    robot_name: str = '',
    package_resolver: Optional[Callable[[str], str]] = None,
) -> Optional[Dict[str, Any]]:
    """Find the matching agent body entry inside a scene YAML (if any)."""
    bodies = _load_scene_bodies_recursive(config_path, package_resolver, set())
    agents = [b for b in bodies if b.get('agent', False)]
    for body in agents:
        bname = str(body.get('name', ''))
        resolved_bname = bname.replace(
            '${robot_name}', str(body.get('_file_robot_name') or robot_name)
        )
        if robot_name and (bname in (robot_name, '${robot_name}') or resolved_bname == robot_name):
            return body
    if not robot_name and len(agents) == 1:
        return agents[0]
    return None


def resolve_robot_spawn_pose(
    config_path: Path,
    robot_name: str = '',
    package_resolver: Optional[Callable[[str], str]] = None,
) -> PoseTuple:
    """Resolve the robot's world COM spawn pose from an Environment manifest or scene YAML."""
    if not config_path.is_file():
        return ZERO_POS, IDENTITY_QUAT_XYZW
    raw = yaml.safe_load(config_path.read_text(encoding='utf-8')) or {}
    if not isinstance(raw, dict):
        return ZERO_POS, IDENTITY_QUAT_XYZW
    is_env_manifest = 'cell' in raw or 'robots' in raw or 'task_props' in raw
    if is_env_manifest:
        robots = raw.get('robots') or []
        chosen = None
        if robot_name:
            chosen = next(
                (r for r in robots if isinstance(r, dict) and r.get('name') == robot_name),
                None,
            )
        elif len(robots) == 1 and isinstance(robots[0], dict):
            chosen = robots[0]
        if isinstance(chosen, dict):
            pos_raw = chosen.get('pos', ZERO_POS)
            rot_raw = chosen.get('rot', IDENTITY_QUAT_XYZW)
            return (
                (float(pos_raw[0]), float(pos_raw[1]), float(pos_raw[2])),
                _quat_normalize(rot_raw),
            )
    agent = _find_scene_agent_body(config_path, robot_name, package_resolver)
    if agent is not None:
        pos = agent.get('pos', ZERO_POS)
        rot = agent.get('rot', IDENTITY_QUAT_XYZW)
        return (
            (float(pos[0]), float(pos[1]), float(pos[2])),
            _quat_normalize(rot),
        )
    return ZERO_POS, IDENTITY_QUAT_XYZW


def resolve_robot_ik_base_pose(
    config_path: Path,
    robot_name: str = '',
    robot_urdf: str = '',
    robot_base_frame: str = '',
    package_resolver: Optional[Callable[[str], str]] = None,
) -> PoseTuple:
    """Resolve the robot IK base-frame world pose from config, URDF, and base frame."""
    spawn_pos, spawn_rot = resolve_robot_spawn_pose(
        config_path, robot_name=robot_name, package_resolver=package_resolver
    )
    urdf_spec = str(robot_urdf or '').strip()
    if not urdf_spec and config_path.is_file():
        raw = yaml.safe_load(config_path.read_text(encoding='utf-8')) or {}
        if isinstance(raw, dict) and not ('cell' in raw or 'robots' in raw or 'task_props' in raw):
            agent = _find_scene_agent_body(config_path, robot_name, package_resolver)
            if agent is not None:
                raw_urdf = str(agent.get('urdf', '') or '').strip()
                sub_name = str(agent.get('_file_robot_name') or robot_name)
                urdf_spec = raw_urdf.replace('${robot_name}', sub_name)
    if urdf_spec:
        urdf_path = resolve_resource_path(
            urdf_spec, base_dir=config_path.parent, package_resolver=package_resolver
        )
        if urdf_path.is_file():
            try:
                root_elem = ET.parse(urdf_path).getroot()  # nosec B314
                root_link, poses = _extract_urdf_link_poses(root_elem, spawn_pos, spawn_rot)
                if robot_base_frame and robot_base_frame in poses:
                    return poses[robot_base_frame]
                if root_link and root_link in poses:
                    return poses[root_link]
            except Exception:
                pass
    return spawn_pos, spawn_rot


def _extract_urdf_link_poses(
    root_elem: ET.Element,
    root_world_pos: Tuple[float, float, float],
    root_world_rot: Tuple[float, float, float, float],
) -> Tuple[str, Dict[str, Tuple[Tuple[float, float, float], Tuple[float, float, float, float]]]]:
    """Compute world poses of the URDF root link and all fixed-joint descendants."""
    links = [el.attrib.get('name', '') for el in root_elem.findall('link')]
    child_links: Set[str] = set()
    fixed_children: Dict[str, List[Tuple[str, PoseTuple]]] = {}
    for joint in root_elem.findall('joint'):
        parent_el = joint.find('parent')
        child_el = joint.find('child')
        if parent_el is None or child_el is None:
            continue
        p_name = parent_el.attrib.get('link', '')
        c_name = child_el.attrib.get('link', '')
        if not p_name or not c_name:
            continue
        child_links.add(c_name)
        if joint.attrib.get('type', 'fixed') == 'fixed':
            j_pos, j_rot = _parse_origin(joint.find('origin'))
            fixed_children.setdefault(p_name, []).append((c_name, (j_pos, j_rot)))

    root_link = next((name for name in links if name and name not in child_links), '')
    if not root_link:
        return '', {}

    # Account for root link <inertial><origin> because scene poses give COM pose.
    inertial_pos, inertial_rot = ZERO_POS, IDENTITY_QUAT_XYZW
    for link_el in root_elem.findall('link'):
        if link_el.attrib.get('name') == root_link:
            inertial_el = link_el.find('inertial')
            if inertial_el is not None:
                inertial_pos, inertial_rot = _parse_origin(inertial_el.find('origin'))
            break
    inv_in_pos, inv_in_rot = _pose_invert(inertial_pos, inertial_rot)
    base_pos, base_rot = _pose_compose(
        root_world_pos, root_world_rot, inv_in_pos, inv_in_rot
    )

    poses: Dict[str, PoseTuple] = {root_link: (base_pos, base_rot)}
    stack = [root_link]
    while stack:
        current = stack.pop()
        cur_pos, cur_rot = poses[current]
        for child_name, (j_pos, j_rot) in fixed_children.get(current, []):
            if child_name in poses:
                continue
            poses[child_name] = _pose_compose(cur_pos, cur_rot, j_pos, j_rot)
            stack.append(child_name)
    return root_link, poses


def extract_body_colliders(
    body: Dict[str, Any],
    robot_pos: Sequence[float] = ZERO_POS,
    robot_rot_xyzw: Sequence[float] = IDENTITY_QUAT_XYZW,
    z_offset_m: float = 0.0,
    package_resolver: Optional[Callable[[str], str]] = None,
) -> List[ColliderSpec]:
    """Extract primitive PEG colliders from one static scene body URDF."""
    body_name = str(body.get('name', '')).strip()
    urdf_spec = str(body.get('urdf', '') or '').strip()
    if not body_name or not urdf_spec:
        return []

    urdf_path = resolve_resource_path(urdf_spec, package_resolver=package_resolver)
    if not urdf_path.is_file():
        return []

    root_elem = ET.parse(urdf_path).getroot()  # nosec B314
    raw_pos = body.get('pos', ZERO_POS)
    raw_rot = body.get('rot', IDENTITY_QUAT_XYZW)
    world_com_pos = (
        float(raw_pos[0]),
        float(raw_pos[1]),
        float(raw_pos[2]) + float(z_offset_m),
    )
    world_com_rot = _quat_normalize(raw_rot)

    _, link_poses = _extract_urdf_link_poses(root_elem, world_com_pos, world_com_rot)
    inv_robot_pos, inv_robot_rot = _pose_invert(robot_pos, robot_rot_xyzw)

    colliders: List[ColliderSpec] = []
    for link_el in root_elem.findall('link'):
        link_name = link_el.attrib.get('name', '')
        if link_name not in link_poses:
            continue
        link_pos, link_rot = link_poses[link_name]
        for idx, col_el in enumerate(link_el.findall('collision')):
            geom_el = col_el.find('geometry')
            if geom_el is None:
                continue
            col_pos, col_rot = _parse_origin(col_el.find('origin'))
            w_pos, w_rot = _pose_compose(link_pos, link_rot, col_pos, col_rot)
            b_pos, b_rot = _pose_compose(inv_robot_pos, inv_robot_rot, w_pos, w_rot)

            box_el = geom_el.find('box')
            if box_el is not None and box_el.attrib.get('size'):
                dims = [float(v) for v in box_el.attrib['size'].split()]
                if len(dims) == 3:
                    colliders.append(ColliderSpec(
                        name=f'{body_name}/{link_name}_box_{idx}',
                        shape_type='box',
                        position=b_pos,
                        orientation_xyzw=b_rot,
                        world_pos=w_pos,
                        world_rot_xyzw=w_rot,
                        half_extents=(dims[0] * 0.5, dims[1] * 0.5, dims[2] * 0.5),
                    ))
                continue

            sphere_el = geom_el.find('sphere')
            if sphere_el is not None and sphere_el.attrib.get('radius'):
                colliders.append(ColliderSpec(
                    name=f'{body_name}/{link_name}_sphere_{idx}',
                    shape_type='sphere',
                    position=b_pos,
                    orientation_xyzw=b_rot,
                    world_pos=w_pos,
                    world_rot_xyzw=w_rot,
                    radius=float(sphere_el.attrib['radius']),
                ))
                continue

            cyl_el = geom_el.find('cylinder')
            if (
                cyl_el is not None
                and cyl_el.attrib.get('radius')
                and cyl_el.attrib.get('length')
            ):
                colliders.append(ColliderSpec(
                    name=f'{body_name}/{link_name}_cylinder_{idx}',
                    shape_type='cylinder',
                    position=b_pos,
                    orientation_xyzw=b_rot,
                    world_pos=w_pos,
                    world_rot_xyzw=w_rot,
                    radius=float(cyl_el.attrib['radius']),
                    length=float(cyl_el.attrib['length']),
                ))

    return colliders


def build_colliders_from_config(
    config_spec: str,
    robot_pos: Optional[Sequence[float]] = None,
    robot_rot_xyzw: Optional[Sequence[float]] = None,
    robot_name: str = '',
    robot_urdf: str = '',
    robot_base_frame: str = '',
    excluded_objects: Sequence[str] = (),
    body_z_offsets: Optional[Dict[str, float]] = None,
    include_task_props: bool = False,
    package_resolver: Optional[Callable[[str], str]] = None,
) -> List[ColliderSpec]:
    """Load a Cell or Environment config and return all static PEG colliders."""
    bodies, _ = load_cell_bodies(
        config_spec,
        include_task_props=include_task_props,
        robot_name=robot_name,
        package_resolver=package_resolver,
    )
    if robot_pos is None or robot_rot_xyzw is None:
        config_path = resolve_resource_path(config_spec, package_resolver=package_resolver)
        auto_pos, auto_rot = resolve_robot_ik_base_pose(
            config_path,
            robot_name=robot_name,
            robot_urdf=robot_urdf,
            robot_base_frame=robot_base_frame,
            package_resolver=package_resolver,
        )
    else:
        auto_pos, auto_rot = ZERO_POS, IDENTITY_QUAT_XYZW
    eff_pos = robot_pos if robot_pos is not None else auto_pos
    eff_rot = robot_rot_xyzw if robot_rot_xyzw is not None else auto_rot
    excluded = {str(name).strip() for name in excluded_objects if str(name).strip()}
    z_offsets = {str(k): float(v) for k, v in (body_z_offsets or {}).items()}

    colliders: List[ColliderSpec] = []
    for body in bodies:
        name = str(body.get('name', '')).strip()
        if not name or name in excluded:
            continue
        colliders.extend(extract_body_colliders(
            body,
            robot_pos=eff_pos,
            robot_rot_xyzw=eff_rot,
            z_offset_m=z_offsets.get(name, 0.0),
            package_resolver=package_resolver,
        ))
    return colliders


def collider_to_peg_json(spec: ColliderSpec) -> str:
    """Serialize a ColliderSpec to AddCollisionConstraint.Request.json_data."""
    payload: Dict[str, Any] = {
        'name': spec.name,
        'type': spec.shape_type,
        'position': [float(v) for v in spec.position],
        'orientation': [float(v) for v in spec.orientation_xyzw],
    }
    if spec.shape_type == 'box' and spec.half_extents is not None:
        payload['half_extents'] = [float(v) for v in spec.half_extents]
    elif spec.shape_type == 'sphere' and spec.radius is not None:
        payload['radius'] = float(spec.radius)
    elif (
        spec.shape_type == 'cylinder'
        and spec.radius is not None
        and spec.length is not None
    ):
        payload['radius'] = float(spec.radius)
        payload['length'] = float(spec.length)
    return json.dumps(payload)


def main() -> None:
    """ROS 2 entry point for env_to_colliders_node."""
    from policy_execution_guardrails_msgs.srv import AddCollisionConstraint
    import rclpy
    from rclpy.clock import Clock, ClockType
    from rclpy.node import Node
    from visualization_msgs.msg import Marker, MarkerArray

    class EnvToCollidersNode(Node):
        """Publish static Cell/Environment colliders to PEG and optional RViz markers."""

        def __init__(self) -> None:
            super().__init__('env_to_colliders')
            self.declare_parameter('env_or_cell_config', '')
            self.declare_parameter('target_services', [''])
            self.declare_parameter('excluded_objects', [''])
            self.declare_parameter('robot_name', '')
            self.declare_parameter('robot_urdf', '')
            self.declare_parameter('robot_base_frame', '')
            self.declare_parameter('robot_pos', [0.0, 0.0, 0.0])
            self.declare_parameter('robot_rot', [0.0, 0.0, 0.0, 1.0])
            self.declare_parameter('use_manifest_robot_pose', False)
            self.declare_parameter('body_z_offsets_json', '{}')
            self.declare_parameter('include_task_props', False)
            self.declare_parameter('sync_rate_hz', DEFAULT_SYNC_RATE_HZ)
            self.declare_parameter('marker_topic', DEFAULT_MARKER_TOPIC)
            self.declare_parameter('marker_frame_id', DEFAULT_MARKER_FRAME)

            config_spec = str(self.get_parameter('env_or_cell_config').value).strip()
            if not config_spec:
                raise ValueError("Parameter 'env_or_cell_config' is required")

            raw_services = list(self.get_parameter('target_services').value or [])
            self._targets = [
                str(svc).strip().rstrip('/') for svc in raw_services if str(svc).strip()
            ]
            excluded = list(self.get_parameter('excluded_objects').value or [])
            robot_name = str(self.get_parameter('robot_name').value).strip()
            robot_urdf = str(self.get_parameter('robot_urdf').value).strip()
            robot_base_frame = str(self.get_parameter('robot_base_frame').value).strip()
            use_manifest_pose = bool(self.get_parameter('use_manifest_robot_pose').value)
            robot_pos = None if use_manifest_pose else list(self.get_parameter('robot_pos').value)
            robot_rot = None if use_manifest_pose else list(self.get_parameter('robot_rot').value)
            offsets_raw = str(self.get_parameter('body_z_offsets_json').value or '{}').strip()
            body_z_offsets = json.loads(offsets_raw) if offsets_raw else {}
            include_props = bool(self.get_parameter('include_task_props').value)

            self._colliders = build_colliders_from_config(
                config_spec=config_spec,
                robot_pos=robot_pos,
                robot_rot_xyzw=robot_rot,
                robot_name=robot_name,
                robot_urdf=robot_urdf,
                robot_base_frame=robot_base_frame,
                excluded_objects=excluded,
                body_z_offsets=body_z_offsets,
                include_task_props=include_props,
            )
            self.get_logger().info(
                f"Loaded {len(self._colliders)} static colliders from '{config_spec}' "
                f'for targets {self._targets}'
            )

            self._add_clients = {
                svc: self.create_client(AddCollisionConstraint, f'{svc}/add_collision')
                for svc in self._targets
            }
            self._registered: Dict[str, Set[str]] = {svc: set() for svc in self._targets}
            self._in_flight: Dict[str, Optional[Tuple[str, int, float]]] = {
                svc: None for svc in self._targets
            }
            self._attempt_seq = 0
            self._was_ready: Dict[str, bool] = {svc: False for svc in self._targets}

            self._marker_frame = str(self.get_parameter('marker_frame_id').value)
            marker_topic = str(self.get_parameter('marker_topic').value).strip()
            self._marker_pub = (
                self.create_publisher(MarkerArray, marker_topic, 1) if marker_topic else None
            )

            steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
            sync_rate = max(float(self.get_parameter('sync_rate_hz').value), 0.2)
            self._sync_timer = self.create_timer(
                1.0 / sync_rate, self._sync_tick, clock=steady_clock
            )
            self._marker_timer = self.create_timer(
                1.0 / DEFAULT_MARKER_RATE_HZ, self._publish_markers, clock=steady_clock
            )

        def _send_next(self, svc: str) -> None:
            if self._in_flight[svc] is not None:
                return
            client = self._add_clients[svc]
            if not client.service_is_ready():
                return
            for spec in self._colliders:
                if spec.name in self._registered[svc]:
                    continue
                req = AddCollisionConstraint.Request()
                req.json_data = collider_to_peg_json(spec)
                self._attempt_seq += 1
                token = self._attempt_seq
                self._in_flight[svc] = (spec.name, token, time.monotonic())
                future = client.call_async(req)
                future.add_done_callback(
                    lambda fut, s=svc, n=spec.name, tok=token: self._on_add_done(s, n, tok, fut)
                )
                return

        def _sync_tick(self) -> None:
            now = time.monotonic()
            for svc, client in self._add_clients.items():
                ready = client.service_is_ready()
                if not ready:
                    if self._was_ready[svc]:
                        self.get_logger().info(
                            f"Target '{svc}' unavailable; will re-register colliders on restart"
                        )
                        self._registered[svc].clear()
                        self._in_flight[svc] = None
                    self._was_ready[svc] = False
                    continue

                self._was_ready[svc] = True
                active = self._in_flight[svc]
                if active is not None and (now - active[2]) >= REQUEST_TIMEOUT_S:
                    self.get_logger().warn(
                        f"Timed out adding '{active[0]}' on '{svc}' after "
                        f'{REQUEST_TIMEOUT_S:.1f}s; retrying'
                    )
                    self._in_flight[svc] = None
                self._send_next(svc)

        def _on_add_done(self, svc: str, name: str, token: int, future: Any) -> None:
            active = self._in_flight[svc]
            if active is None or active[0] != name or active[1] != token:
                return
            self._in_flight[svc] = None
            try:
                res = future.result()
            except Exception as exc:
                self.get_logger().warn(f"Failed adding '{name}' on '{svc}': {exc}")
                return
            if res is not None and res.success:
                self._registered[svc].add(name)
                if len(self._registered[svc]) == len(self._colliders):
                    self.get_logger().info(
                        f"Registered all {len(self._colliders)} static colliders on '{svc}'"
                    )
                else:
                    self._send_next(svc)
            else:
                msg = getattr(res, 'message', 'unknown error') if res is not None else 'no response'
                self.get_logger().warn(f"Rejected collider '{name}' on '{svc}': {msg}")

        def _publish_markers(self) -> None:
            if self._marker_pub is None or self._marker_pub.get_subscription_count() == 0:
                return
            array = MarkerArray()
            stamp = self.get_clock().now().to_msg()
            for idx, spec in enumerate(self._colliders):
                marker = Marker()
                marker.header.stamp = stamp
                marker.header.frame_id = self._marker_frame
                marker.ns = 'cell_colliders'
                marker.id = idx
                marker.action = Marker.ADD
                marker.pose.position.x = spec.world_pos[0]
                marker.pose.position.y = spec.world_pos[1]
                marker.pose.position.z = spec.world_pos[2]
                marker.pose.orientation.x = spec.world_rot_xyzw[0]
                marker.pose.orientation.y = spec.world_rot_xyzw[1]
                marker.pose.orientation.z = spec.world_rot_xyzw[2]
                marker.pose.orientation.w = spec.world_rot_xyzw[3]
                if spec.shape_type == 'box' and spec.half_extents is not None:
                    marker.type = Marker.CUBE
                    marker.scale.x = spec.half_extents[0] * 2.0
                    marker.scale.y = spec.half_extents[1] * 2.0
                    marker.scale.z = spec.half_extents[2] * 2.0
                elif spec.shape_type == 'sphere' and spec.radius is not None:
                    marker.type = Marker.SPHERE
                    diam = spec.radius * 2.0
                    marker.scale.x = diam
                    marker.scale.y = diam
                    marker.scale.z = diam
                elif (
                    spec.shape_type == 'cylinder'
                    and spec.radius is not None
                    and spec.length is not None
                ):
                    marker.type = Marker.CYLINDER
                    diam = spec.radius * 2.0
                    marker.scale.x = diam
                    marker.scale.y = diam
                    marker.scale.z = spec.length
                marker.color.r = DEFAULT_MARKER_RGBA[0]
                marker.color.g = DEFAULT_MARKER_RGBA[1]
                marker.color.b = DEFAULT_MARKER_RGBA[2]
                marker.color.a = DEFAULT_MARKER_RGBA[3]
                array.markers.append(marker)
            self._marker_pub.publish(array)

    rclpy.init()
    node = EnvToCollidersNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
