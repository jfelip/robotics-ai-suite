# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""URDF parsing, mesh conversion, and MuJoCo 4 MjSpec scene compilation."""

from dataclasses import dataclass, field
import hashlib
import json
from pathlib import Path
import tempfile
from typing import Dict, List, Optional, Sequence, Set, Tuple
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from physics_sim_py.urdf_utils import parse_visual_info

from .contact_forces import MujocoFTSensor
from .control_mode import (
    DEFAULT_MAX_VELOCITY_LIMIT,
    DEFAULT_MIN_EFFORT_LIMIT,
    JointActuatorSpec,
)
from .math_utils import (
    rpy_to_quat_xyzw,
    transform_invert,
    transform_multiply,
    xyzw_to_wxyz,
)

try:
    from ament_index_python.packages import get_package_share_directory
except ImportError:  # pragma: no cover
    get_package_share_directory = None

MIN_LINK_MASS = 1e-4
MIN_LINK_INERTIA = 1e-6
DEFAULT_REVOLUTE_ARMATURE = 0.05
DEFAULT_PRISMATIC_ARMATURE = 0.005
DEFAULT_JOINT_DAMPING = 0.1
DEFAULT_CABLE_BEND_STIFFNESS = 0.4
DEFAULT_CABLE_TWIST_STIFFNESS = 1.0
DEFAULT_CABLE_DAMPING = 0.05
DEFAULT_CABLE_ARMATURE = 0.001
DEFAULT_CONTACT_FRICTION = (1.0, 0.005, 0.0001)
DEFAULT_CONTACT_CONDIM = 3
SPINNING_CONTACT_CONDIM = 4
ROLLING_CONTACT_CONDIM = 6
DEFAULT_SOLREF = (0.004, 1.0)
DEFAULT_SOLIMP = (0.95, 0.99, 0.001, 0.5, 2.0)
DEFAULT_MIMIC_SOLREF = (0.02, 1.0)
DEFAULT_LIMIT_SOLREF = (0.008, 1.0)
SELF_COLLISION_SAMPLES = 200
SELF_COLLISION_THRESHOLD = 0.7
MOVABLE_JOINT_TYPES = frozenset({'revolute', 'continuous', 'prismatic'})
URDF_WORLD_ALIAS = '__urdf_world__'
MESH_CACHE_DIR = Path(tempfile.gettempdir()) / 'rpp_mujoco_mesh_cache'
SELF_COLLISION_CACHE_DIR = Path(tempfile.gettempdir()) / 'rpp_mujoco_self_collision_cache'


def _mj_link_name(link_name: str) -> str:
    """Map reserved URDF link name 'world' to a non-reserved MuJoCo body name."""
    return URDF_WORLD_ALIAS if link_name == 'world' else link_name


def _urdf_link_name(mj_name: str) -> str:
    """Map the MuJoCo alias back to the original URDF link name."""
    return 'world' if mj_name == URDF_WORLD_ALIAS else mj_name


@dataclass
class ParsedJointInfo:
    """Metadata for a single URDF joint."""

    name: str
    joint_type: str
    parent_link: str
    child_link: str
    lower: float
    upper: float
    effort_limit: float
    velocity_limit: float
    mimic_parent: Optional[str] = None
    mimic_multiplier: float = 1.0
    mimic_offset: float = 0.0


@dataclass
class ParsedLinkContact:
    """Contact friction parameters parsed from a URDF link <contact> block."""

    lateral_friction: float = DEFAULT_CONTACT_FRICTION[0]
    spinning_friction: float = DEFAULT_CONTACT_FRICTION[1]
    rolling_friction: float = DEFAULT_CONTACT_FRICTION[2]
    condim: int = DEFAULT_CONTACT_CONDIM


@dataclass
class ParsedURDF:
    """Static metadata parsed from a URDF before MuJoCo compilation."""

    urdf_path: str
    cache_urdf_path: str
    base_link: str
    link_names: List[str]
    root_inertial_pos: np.ndarray
    root_inertial_quat_xyzw: np.ndarray
    joints: List[ParsedJointInfo]
    movable_joints: List[ParsedJointInfo]
    visual_info: List[dict]
    visual_mesh_path: Optional[bytes]
    collision_mesh_path: Optional[bytes]
    visual_origin_pos: np.ndarray
    visual_origin_quat_xyzw: np.ndarray
    collision_origin_pos: np.ndarray
    collision_origin_quat_xyzw: np.ndarray
    normalized_xml: str
    is_ground_plane: bool = False
    link_contacts: Dict[str, ParsedLinkContact] = field(default_factory=dict)


@dataclass
class BodyEntry:
    """Registered body definition kept across MjSpec rebuilds."""

    body_id: int
    name: str
    parsed: ParsedURDF
    position: np.ndarray
    orientation_xyzw: np.ndarray
    fix_base: bool
    agent: bool
    options: dict
    ft_sensors: Dict[str, MujocoFTSensor] = field(default_factory=dict)
    initial_joint_values: Dict[int, float] = field(default_factory=dict)
    # Compiled MuJoCo bindings populated by compile_scene().
    prefix: str = ''
    root_mj_body_id: int = -1
    initial_root_pos: Optional[np.ndarray] = None
    initial_root_quat_wxyz: Optional[np.ndarray] = None
    free_qpos_adr: int = -1
    free_dof_adr: int = -1
    link_to_mj_body_id: Dict[str, int] = field(default_factory=dict)
    joint_specs: List[JointActuatorSpec] = field(default_factory=list)
    links_info_cache: Optional[List[dict]] = None
    flex_id: int = -1
    flex_vert_adr: int = 0
    flex_vert_num: int = 0
    flex_vert_names: Dict[str, int] = field(default_factory=dict)
    flex_dim: int = 2
    flex_spacing: Tuple[float, float, float] = (0.03, 0.03, 0.03)
    flex_radius: float = 0.003
    flex_rgba: Tuple[float, float, float, float] = (0.2, 0.5, 0.85, 1.0)
    flex_quat_wxyz: Optional[np.ndarray] = None
    flex_initial_body_pos: Dict[int, np.ndarray] = field(default_factory=dict)


@dataclass
class AttachmentEntry:
    """Rigid weld attachment between a parent link and a child link."""

    child_body_id: int
    parent_body_id: int
    parent_link_name: str
    child_link_name: str
    rel_pos: np.ndarray
    rel_quat_xyzw: np.ndarray
    disable_collisions: bool = True


def _parse_vec3(attr: Optional[str], default: Sequence[float]) -> np.ndarray:
    if not attr:
        return np.asarray(default, dtype=float)
    parts = [float(tok) for tok in attr.split()]
    if len(parts) != 3:
        return np.asarray(default, dtype=float)
    return np.asarray(parts, dtype=float)


def _parse_origin(elem: Optional[ET.Element]) -> Tuple[np.ndarray, np.ndarray]:
    if elem is None:
        return np.zeros(3, dtype=float), np.array([0.0, 0.0, 0.0, 1.0], dtype=float)
    xyz = _parse_vec3(elem.attrib.get('xyz'), (0.0, 0.0, 0.0))
    rpy = _parse_vec3(elem.attrib.get('rpy'), (0.0, 0.0, 0.0))
    return xyz, rpy_to_quat_xyzw(float(rpy[0]), float(rpy[1]), float(rpy[2]))


def resolve_mesh_path(raw_filename: str, urdf_dir: Path) -> Optional[Path]:
    """Resolve package://, file://, or relative mesh paths to a local Path."""
    if not raw_filename:
        return None
    if raw_filename.startswith('package://'):
        rest = raw_filename[len('package://'):]
        pkg_name, _, rel_path = rest.partition('/')
        if get_package_share_directory is not None and pkg_name:
            try:
                share_dir = Path(get_package_share_directory(pkg_name))
                candidate = share_dir / rel_path
                if candidate.is_file():
                    return candidate
            except Exception:
                pass
        # Fallback: search relative to URDF directory parents.
        for parent in [urdf_dir] + list(urdf_dir.parents):
            candidate = parent / rel_path
            if candidate.is_file():
                return candidate
        return None
    if raw_filename.startswith('file://'):
        path = Path(raw_filename[len('file://'):])
        return path if path.is_file() else None
    path = Path(raw_filename)
    if path.is_absolute():
        return path if path.is_file() else None
    candidate = (urdf_dir / path).resolve()
    return candidate if candidate.is_file() else None


def convert_dae_to_obj(mesh_path: Path) -> Path:
    """Convert a Collada .dae mesh to a content-hashed cached .obj file."""
    MESH_CACHE_DIR.mkdir(parents=True, exist_ok=True)
    digest = hashlib.sha256(mesh_path.read_bytes()).hexdigest()[:24]
    cached_obj = MESH_CACHE_DIR / f'{mesh_path.stem}_{digest}.obj'
    if cached_obj.is_file():
        return cached_obj

    try:
        import collada  # noqa: F401
        import trimesh
    except ImportError as exc:
        raise RuntimeError(
            f'Converting COLLADA mesh {mesh_path} requires trimesh and pycollada.'
        ) from exc

    loaded = trimesh.load(str(mesh_path), force='mesh')
    if isinstance(loaded, trimesh.Scene):
        mesh = loaded.to_mesh()
    else:
        mesh = loaded
    if not isinstance(mesh, trimesh.Trimesh) or len(mesh.faces) == 0:
        raise ValueError(f'No triangle mesh geometry found in {mesh_path}')
    with tempfile.NamedTemporaryFile(
        dir=MESH_CACHE_DIR,
        prefix=f'{cached_obj.stem}_',
        suffix='.obj.tmp',
        delete=False,
    ) as tmp_file:
        tmp_obj = Path(tmp_file.name)
    try:
        mesh.export(str(tmp_obj), file_type='obj')
        tmp_obj.replace(cached_obj)
    except Exception:
        tmp_obj.unlink(missing_ok=True)
        raise
    return cached_obj


def _prepare_collision_mesh(raw_filename: str, urdf_dir: Path) -> Optional[Path]:
    resolved = resolve_mesh_path(raw_filename, urdf_dir)
    if resolved is None:
        return None
    if resolved.suffix.lower() == '.dae':
        return convert_dae_to_obj(resolved)
    return resolved


def _ensure_mujoco_compiler(robot: ET.Element) -> None:
    mujoco_elem = robot.find('mujoco')
    if mujoco_elem is None:
        mujoco_elem = ET.Element('mujoco')
        robot.insert(0, mujoco_elem)
    compiler_elem = mujoco_elem.find('compiler')
    if compiler_elem is None:
        compiler_elem = ET.SubElement(mujoco_elem, 'compiler')
    compiler_elem.set('fusestatic', 'false')
    compiler_elem.set('discardvisual', 'true')
    compiler_elem.set('balanceinertia', 'true')
    compiler_elem.set('boundmass', str(MIN_LINK_MASS))
    compiler_elem.set('boundinertia', str(MIN_LINK_INERTIA))
    compiler_elem.set('strippath', 'false')


def _normalize_urdf_xml(
    root: ET.Element,
    urdf_dir: Path,
) -> str:
    """Produce a MuJoCo-ready URDF XML string from an ElementTree root."""
    clone = ET.fromstring(ET.tostring(root, encoding='unicode'))  # nosec B314
    _ensure_mujoco_compiler(clone)

    for link in clone.findall('link'):
        if link.attrib.get('name') == 'world':
            link.set('name', URDF_WORLD_ALIAS)
        # Remove visuals; rendering is handled by physics_sim_view.
        for visual in list(link.findall('visual')):
            link.remove(visual)
        # Strip <contact> after metadata parsing so MuJoCo avoids unknown-tag warnings.
        for contact in list(link.findall('contact')):
            link.remove(contact)

        # Ensure every link has valid positive inertial properties.
        inertial = link.find('inertial')
        if inertial is None:
            inertial = ET.SubElement(link, 'inertial')
            ET.SubElement(inertial, 'mass', {'value': str(MIN_LINK_MASS)})
            ET.SubElement(inertial, 'inertia', {
                'ixx': str(MIN_LINK_INERTIA), 'ixy': '0', 'ixz': '0',
                'iyy': str(MIN_LINK_INERTIA), 'iyz': '0', 'izz': str(MIN_LINK_INERTIA),
            })
        else:
            mass_elem = inertial.find('mass')
            if mass_elem is None:
                ET.SubElement(inertial, 'mass', {'value': str(MIN_LINK_MASS)})
            else:
                try:
                    mass_val = float(mass_elem.attrib.get('value', '0'))
                except ValueError:
                    mass_val = 0.0
                if not np.isfinite(mass_val) or mass_val < MIN_LINK_MASS:
                    mass_elem.set('value', str(MIN_LINK_MASS))
            inertia_elem = inertial.find('inertia')
            if inertia_elem is None:
                ET.SubElement(inertial, 'inertia', {
                    'ixx': str(MIN_LINK_INERTIA), 'ixy': '0', 'ixz': '0',
                    'iyy': str(MIN_LINK_INERTIA), 'iyz': '0', 'izz': str(MIN_LINK_INERTIA),
                })

        # Resolve collision mesh paths and convert .dae meshes to cached .obj.
        for collision in list(link.findall('collision')):
            geom = collision.find('geometry')
            if geom is None:
                continue
            mesh_elem = geom.find('mesh')
            if mesh_elem is None:
                continue
            raw_file = mesh_elem.attrib.get('filename', '')
            resolved = _prepare_collision_mesh(raw_file, urdf_dir)
            if resolved is not None:
                mesh_elem.set('filename', str(resolved))
            else:
                link.remove(collision)

    for joint in clone.findall('joint'):
        for ref_tag in ('parent', 'child'):
            ref = joint.find(ref_tag)
            if ref is not None and ref.attrib.get('link') == 'world':
                ref.set('link', URDF_WORLD_ALIAS)

    return ET.tostring(clone, encoding='unicode')


def _parse_contact_float(
    contact_elem: ET.Element,
    tag: str,
) -> Optional[float]:
    elem = contact_elem.find(tag)
    if elem is None:
        return None
    try:
        val = float(elem.attrib.get('value', ''))
    except ValueError:
        return None
    return val if np.isfinite(val) and val >= 0.0 else None


def _parse_link_contact(link_elem: ET.Element) -> Optional[ParsedLinkContact]:
    contact_elem = link_elem.find('contact')
    if contact_elem is None:
        return None
    lateral = _parse_contact_float(contact_elem, 'lateral_friction')
    spinning = _parse_contact_float(contact_elem, 'spinning_friction')
    rolling = _parse_contact_float(contact_elem, 'rolling_friction')
    if lateral is None and spinning is None and rolling is None:
        return None

    lat_val = DEFAULT_CONTACT_FRICTION[0] if lateral is None else lateral
    spin_val = DEFAULT_CONTACT_FRICTION[1] if spinning is None else spinning
    roll_val = DEFAULT_CONTACT_FRICTION[2] if rolling is None else rolling

    if rolling is not None and rolling > 0.0:
        condim = ROLLING_CONTACT_CONDIM
    elif spinning is not None and spinning > 0.0:
        condim = SPINNING_CONTACT_CONDIM
    else:
        condim = DEFAULT_CONTACT_CONDIM

    return ParsedLinkContact(
        lateral_friction=lat_val,
        spinning_friction=spin_val,
        rolling_friction=roll_val,
        condim=condim,
    )


def parse_urdf_metadata(
    urdf_path: str,
    original_urdf_path: Optional[str] = None,
) -> ParsedURDF:
    """Parse a URDF file into metadata plus a MuJoCo-normalized XML string."""
    if not urdf_path:
        return ParsedURDF(
            urdf_path='',
            cache_urdf_path='',
            base_link='ground_plane',
            link_names=['ground_plane'],
            root_inertial_pos=np.zeros(3, dtype=float),
            root_inertial_quat_xyzw=np.array([0.0, 0.0, 0.0, 1.0], dtype=float),
            joints=[],
            movable_joints=[],
            visual_info=[],
            visual_mesh_path=None,
            collision_mesh_path=None,
            visual_origin_pos=np.zeros(3, dtype=float),
            visual_origin_quat_xyzw=np.array([0.0, 0.0, 0.0, 1.0], dtype=float),
            collision_origin_pos=np.zeros(3, dtype=float),
            collision_origin_quat_xyzw=np.array([0.0, 0.0, 0.0, 1.0], dtype=float),
            normalized_xml='',
            is_ground_plane=True,
        )

    path = Path(urdf_path)
    urdf_dir = Path(original_urdf_path).parent if original_urdf_path else path.parent
    tree = ET.parse(path)  # nosec B314
    root = tree.getroot()

    links_by_name: Dict[str, ET.Element] = {}
    link_order: List[str] = []
    link_contacts: Dict[str, ParsedLinkContact] = {}
    for link in root.findall('link'):
        lname = link.attrib['name']
        links_by_name[lname] = link
        link_order.append(lname)
        contact = _parse_link_contact(link)
        if contact is not None:
            link_contacts[lname] = contact

    joints: List[ParsedJointInfo] = []
    movable_joints: List[ParsedJointInfo] = []
    child_links: Set[str] = set()
    for joint in root.findall('joint'):
        jname = joint.attrib['name']
        jtype = joint.attrib.get('type', 'fixed')
        parent_elem = joint.find('parent')
        child_elem = joint.find('child')
        if parent_elem is None or child_elem is None:
            continue
        parent_link = parent_elem.attrib['link']
        child_link = child_elem.attrib['link']
        child_links.add(child_link)

        limit_elem = joint.find('limit')
        if jtype == 'continuous':
            lower, upper = -np.inf, np.inf
        elif limit_elem is not None:
            lower = float(limit_elem.attrib.get('lower', '-inf'))
            upper = float(limit_elem.attrib.get('upper', 'inf'))
        else:
            lower, upper = -np.inf, np.inf

        effort_limit = DEFAULT_MIN_EFFORT_LIMIT
        velocity_limit = DEFAULT_MAX_VELOCITY_LIMIT
        if limit_elem is not None:
            raw_eff = float(limit_elem.attrib.get('effort', '0'))
            raw_vel = float(limit_elem.attrib.get('velocity', '0'))
            if np.isfinite(raw_eff) and raw_eff > 0.0:
                effort_limit = raw_eff
            if np.isfinite(raw_vel) and raw_vel > 0.0:
                velocity_limit = raw_vel

        mimic_elem = joint.find('mimic')
        mimic_parent = None
        mimic_mult = 1.0
        mimic_off = 0.0
        if mimic_elem is not None:
            mimic_parent = mimic_elem.attrib.get('joint')
            mimic_mult = float(mimic_elem.attrib.get('multiplier', '1.0'))
            mimic_off = float(mimic_elem.attrib.get('offset', '0.0'))

        info = ParsedJointInfo(
            name=jname,
            joint_type=jtype,
            parent_link=parent_link,
            child_link=child_link,
            lower=lower,
            upper=upper,
            effort_limit=effort_limit,
            velocity_limit=velocity_limit,
            mimic_parent=mimic_parent,
            mimic_multiplier=mimic_mult,
            mimic_offset=mimic_off,
        )
        joints.append(info)
        if jtype in MOVABLE_JOINT_TYPES:
            movable_joints.append(info)

    root_candidates = [name for name in link_order if name not in child_links]
    base_link = root_candidates[0] if root_candidates else link_order[0]
    ordered_links = [base_link] + [j.child_link for j in joints]

    base_elem = links_by_name[base_link]
    root_inertial_pos, root_inertial_quat = _parse_origin(
        base_elem.find('inertial/origin')
    )

    visual_mesh_path = None
    visual_origin_pos = np.zeros(3, dtype=float)
    visual_origin_quat = np.array([0.0, 0.0, 0.0, 1.0], dtype=float)
    first_visual = base_elem.find('visual')
    if first_visual is not None:
        visual_origin_pos, visual_origin_quat = _parse_origin(first_visual.find('origin'))
        vis_mesh = first_visual.find('geometry/mesh')
        if vis_mesh is not None:
            resolved_vis = resolve_mesh_path(vis_mesh.attrib.get('filename', ''), urdf_dir)
            if resolved_vis is not None:
                visual_mesh_path = str(resolved_vis).encode('utf-8')

    collision_mesh_path = None
    collision_origin_pos = np.zeros(3, dtype=float)
    collision_origin_quat = np.array([0.0, 0.0, 0.0, 1.0], dtype=float)
    first_collision = base_elem.find('collision')
    if first_collision is not None:
        collision_origin_pos, collision_origin_quat = _parse_origin(
            first_collision.find('origin')
        )
        col_mesh = first_collision.find('geometry/mesh')
        if col_mesh is not None:
            resolved_col = resolve_mesh_path(col_mesh.attrib.get('filename', ''), urdf_dir)
            if resolved_col is not None:
                collision_mesh_path = str(resolved_col).encode('utf-8')

    visual_source = original_urdf_path if original_urdf_path else urdf_path
    visual_info = parse_visual_info(visual_source)
    normalized_xml = _normalize_urdf_xml(root, urdf_dir)

    return ParsedURDF(
        urdf_path=urdf_path,
        cache_urdf_path=visual_source,
        base_link=base_link,
        link_names=ordered_links,
        root_inertial_pos=root_inertial_pos,
        root_inertial_quat_xyzw=root_inertial_quat,
        joints=joints,
        movable_joints=movable_joints,
        visual_info=visual_info,
        visual_mesh_path=visual_mesh_path,
        collision_mesh_path=collision_mesh_path,
        visual_origin_pos=visual_origin_pos,
        visual_origin_quat_xyzw=visual_origin_quat,
        collision_origin_pos=collision_origin_pos,
        collision_origin_quat_xyzw=collision_origin_quat,
        normalized_xml=normalized_xml,
        is_ground_plane=False,
        link_contacts=link_contacts,
    )


def _rigid_cluster_exclusions(parsed: ParsedURDF) -> Set[Tuple[str, str]]:
    """Return link pairs connected by fixed joints or direct parent-child links."""
    parent_map = {link: link for link in parsed.link_names}

    def find(node: str) -> str:
        while parent_map[node] != node:
            parent_map[node] = parent_map[parent_map[node]]
            node = parent_map[node]
        return node

    def union(a: str, b: str) -> None:
        ra, rb = find(a), find(b)
        if ra != rb:
            parent_map[rb] = ra

    direct_pairs: Set[Tuple[str, str]] = set()
    for joint in parsed.joints:
        if joint.parent_link in parent_map and joint.child_link in parent_map:
            pair = tuple(sorted((joint.parent_link, joint.child_link)))
            direct_pairs.add(pair)
            if joint.joint_type == 'fixed':
                union(joint.parent_link, joint.child_link)

    clusters: Dict[str, List[str]] = {}
    for link in parsed.link_names:
        clusters.setdefault(find(link), []).append(link)

    excluded: Set[Tuple[str, str]] = set(direct_pairs)
    for members in clusters.values():
        for i in range(len(members)):
            for j in range(i + 1, len(members)):
                excluded.add(tuple(sorted((members[i], members[j]))))

    # Also exclude pairs between links in two clusters bridged by a single joint.
    for joint in parsed.joints:
        if joint.joint_type == 'fixed':
            continue
        if joint.parent_link not in parent_map or joint.child_link not in parent_map:
            continue
        c_parent = clusters.get(find(joint.parent_link), [])
        c_child = clusters.get(find(joint.child_link), [])
        for la in c_parent:
            for lb in c_child:
                if la != lb:
                    excluded.add(tuple(sorted((la, lb))))
    return excluded


def _urdf_cache_hash(cache_urdf_path: str, fallback_xml: str) -> str:
    path = Path(cache_urdf_path)
    if path.is_file():
        return hashlib.sha256(path.read_bytes()).hexdigest()[:20]
    return hashlib.sha256(fallback_xml.encode('utf-8')).hexdigest()[:20]


def _detect_always_on_self_collisions(parsed: ParsedURDF) -> List[Tuple[str, str]]:
    """Detect link pairs that collide across random joint configurations."""
    if len(parsed.link_names) < 2 or not parsed.movable_joints:
        return []

    SELF_COLLISION_CACHE_DIR.mkdir(parents=True, exist_ok=True)
    cache_file = (
        SELF_COLLISION_CACHE_DIR
        / f'{_urdf_cache_hash(parsed.cache_urdf_path, parsed.normalized_xml)}.json'
    )
    if cache_file.is_file():
        try:
            loaded = json.loads(cache_file.read_text(encoding='utf-8'))
            return [(str(a), str(b)) for a, b in loaded]
        except Exception:
            pass

    base_excluded = _rigid_cluster_exclusions(parsed)
    try:
        spec = mujoco.MjSpec.from_string(parsed.normalized_xml)
        for la, lb in sorted(base_excluded):
            spec.add_exclude(bodyname1=_mj_link_name(la), bodyname2=_mj_link_name(lb))
        model = spec.compile()
        data = mujoco.MjData(model)
    except Exception:
        return []

    rng = np.random.default_rng(seed=42)
    counts: Dict[Tuple[str, str], int] = {}
    j_ranges: List[Tuple[int, float, float]] = []
    for joint in parsed.movable_joints:
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, joint.name)
        if jid < 0:
            continue
        qadr = int(model.jnt_qposadr[jid])
        lo = joint.lower if np.isfinite(joint.lower) else -np.pi
        hi = joint.upper if np.isfinite(joint.upper) else np.pi
        if lo >= hi:
            lo, hi = -0.5, 0.5
        j_ranges.append((qadr, lo, hi))

    for sample_idx in range(SELF_COLLISION_SAMPLES):
        mujoco.mj_resetData(model, data)
        if sample_idx > 0:
            for qadr, lo, hi in j_ranges:
                data.qpos[qadr] = float(rng.uniform(lo, hi))
        mujoco.mj_forward(model, data)
        seen_in_sample: Set[Tuple[str, str]] = set()
        for con_idx in range(int(data.ncon)):
            con = data.contact[con_idx]
            b1 = int(model.geom_bodyid[int(con.geom1)])
            b2 = int(model.geom_bodyid[int(con.geom2)])
            if b1 == b2 or b1 <= 0 or b2 <= 0:
                continue
            n1 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, b1)
            n2 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, b2)
            if n1 and n2 and n1 != n2:
                pair = tuple(sorted((_urdf_link_name(n1), _urdf_link_name(n2))))
                if pair not in base_excluded:
                    seen_in_sample.add(pair)
        for pair in seen_in_sample:
            counts[pair] = counts.get(pair, 0) + 1

    cutoff = int(SELF_COLLISION_SAMPLES * SELF_COLLISION_THRESHOLD)
    always_on = sorted(pair for pair, cnt in counts.items() if cnt >= cutoff)
    try:
        cache_file.write_text(json.dumps([list(p) for p in always_on]), encoding='utf-8')
    except Exception:
        pass
    return always_on


def _assign_joint_array(mj_joint: object, attr: str, values: Sequence[float]) -> None:
    """Assign scalar or 3-vector joint properties compatible with MuJoCo 3 and 4."""
    current = np.asarray(getattr(mj_joint, attr), dtype=float)
    arr = np.asarray(values, dtype=float)
    if current.ndim == 0:
        setattr(mj_joint, attr, float(arr.flat[0]))
    else:
        padded = np.zeros(current.shape, dtype=float)
        flat_vals = arr.ravel()
        for idx in range(padded.size):
            padded.flat[idx] = float(flat_vals[min(idx, flat_vals.size - 1)])
        setattr(mj_joint, attr, padded)


def _extract_cable_elasticity(options: dict) -> Optional[dict]:
    """Return normalized cable elasticity options when enabled on a body."""
    raw = options.get('cable_elasticity')
    if raw is None:
        raw = options.get('mujoco_cable_plugin')
    if not raw:
        return None
    cfg = dict(raw) if isinstance(raw, dict) else {}
    return {
        'bend': float(cfg.get('bend', DEFAULT_CABLE_BEND_STIFFNESS)),
        'twist': float(cfg.get('twist', DEFAULT_CABLE_TWIST_STIFFNESS)),
        'damping': float(cfg.get('damping', DEFAULT_CABLE_DAMPING)),
        'armature': float(cfg.get('armature', DEFAULT_CABLE_ARMATURE)),
        'passive': bool(cfg.get('passive', True)),
        'joint_type': str(cfg.get('joint_type', '')).lower(),
        'joint_prefix': str(cfg.get('joint_prefix', '')),
        'use_plugin': bool(cfg.get('use_plugin', False)),
    }


def _configure_child_spec(
    child_spec: mujoco.MjSpec,
    entry: BodyEntry,
) -> Set[Tuple[str, str]]:
    """Attach actuators, mimic constraints, F/T sites, and contact defaults."""
    cable_cfg = _extract_cable_elasticity(entry.options)
    # Apply per-link URDF <contact> friction/condim where specified, else defaults.
    for body in child_spec.bodies:
        contact = entry.parsed.link_contacts.get(_urdf_link_name(body.name))
        if contact is not None:
            friction = np.array(
                [contact.lateral_friction, contact.spinning_friction, contact.rolling_friction],
                dtype=float,
            )
            condim = contact.condim
        else:
            friction = np.array(DEFAULT_CONTACT_FRICTION, dtype=float)
            condim = None
        for geom in body.geoms:
            geom.friction = friction
            if condim is not None:
                geom.condim = condim
            geom.solref = np.array(DEFAULT_SOLREF, dtype=float)
            geom.solimp = np.array(DEFAULT_SOLIMP, dtype=float)

    joints_by_name = {j.name: j for j in child_spec.joints}
    bodies_by_name = {b.name: b for b in child_spec.bodies}
    existing_mimic_pairs = {
        (eq.name1, eq.name2)
        for eq in child_spec.equalities
        if eq.type == mujoco.mjtEq.mjEQ_JOINT
    }

    for jinfo in entry.parsed.movable_joints:
        mj_joint = joints_by_name.get(jinfo.name)
        if mj_joint is None:
            continue

        is_cable_joint = (
            cable_cfg is not None
            and jinfo.name.startswith(cable_cfg['joint_prefix'])
        )
        if is_cable_joint:
            if cable_cfg['joint_type'] == 'ball':
                raise ValueError(
                    "cable_elasticity joint_type='ball' is not supported by scalar joint "
                    'state handling; use revolute/hinge joints instead.'
                )
            stiffness = (
                cable_cfg['twist']
                if ('twist' in jinfo.name or 'roll' in jinfo.name)
                else cable_cfg['bend']
            )
            _assign_joint_array(mj_joint, 'stiffness', (stiffness,))
            _assign_joint_array(mj_joint, 'damping', (cable_cfg['damping'],))
            _assign_joint_array(mj_joint, 'armature', (cable_cfg['armature'],))
            if cable_cfg['passive']:
                continue
        else:
            armature_val = np.asarray(mj_joint.armature, dtype=float)
            if np.all(armature_val <= 0.0):
                default_arm = (
                    DEFAULT_PRISMATIC_ARMATURE
                    if jinfo.joint_type == 'prismatic'
                    else DEFAULT_REVOLUTE_ARMATURE
                )
                _assign_joint_array(mj_joint, 'armature', (default_arm,))

            damping_val = np.asarray(mj_joint.damping, dtype=float)
            if np.all(damping_val <= 0.0):
                _assign_joint_array(mj_joint, 'damping', (DEFAULT_JOINT_DAMPING,))

        if (
            jinfo.joint_type == 'prismatic'
            and np.isfinite(jinfo.lower)
            and np.isfinite(jinfo.upper)
        ):
            mj_joint.solref_limit = np.array(DEFAULT_LIMIT_SOLREF, dtype=float)

        act = child_spec.add_actuator()
        act.name = f'{jinfo.name}_act'
        act.target = jinfo.name
        act.trntype = mujoco.mjtTrn.mjTRN_JOINT
        act.dyntype = mujoco.mjtDyn.mjDYN_NONE
        act.gaintype = mujoco.mjtGain.mjGAIN_FIXED
        act.biastype = mujoco.mjtBias.mjBIAS_AFFINE
        act.ctrllimited = False
        act.forcelimited = True
        act.forcerange = np.array([-jinfo.effort_limit, jinfo.effort_limit], dtype=float)
        act.gainprm[0] = 0.0
        act.biasprm[0] = 0.0
        act.biasprm[1] = 0.0
        act.biasprm[2] = 0.0

        # MuJoCo's URDF loader natively creates an mjEQ_JOINT for <mimic>; avoid duplicating it.
        if (
            jinfo.mimic_parent
            and jinfo.mimic_parent in joints_by_name
            and (jinfo.name, jinfo.mimic_parent) not in existing_mimic_pairs
            and (jinfo.mimic_parent, jinfo.name) not in existing_mimic_pairs
        ):
            eq = child_spec.add_equality()
            eq.name = f'{jinfo.name}_mimic'
            eq.type = mujoco.mjtEq.mjEQ_JOINT
            eq.name1 = jinfo.name
            eq.name2 = jinfo.mimic_parent
            eq.data[0] = jinfo.mimic_offset
            eq.data[1] = jinfo.mimic_multiplier
            eq.solref = np.array(DEFAULT_MIMIC_SOLREF, dtype=float)
            existing_mimic_pairs.add((jinfo.name, jinfo.mimic_parent))

    # Add 6-axis force/torque sensor sites and native force + torque sensors.
    joint_child_map = {j.name: j.child_link for j in entry.parsed.joints}
    for sensor in entry.ft_sensors.values():
        child_link = joint_child_map.get(sensor.joint_name, entry.parsed.base_link)
        body_obj = bodies_by_name.get(_mj_link_name(child_link))
        if body_obj is None:
            continue
        site = body_obj.add_site()
        site.name = f'{sensor.name}_ft_site'
        site.pos = np.zeros(3, dtype=float)

        f_sensor = child_spec.add_sensor()
        f_sensor.name = f'{sensor.name}_force'
        f_sensor.type = mujoco.mjtSensor.mjSENS_FORCE
        f_sensor.objtype = mujoco.mjtObj.mjOBJ_SITE
        f_sensor.objname = site.name

        t_sensor = child_spec.add_sensor()
        t_sensor.name = f'{sensor.name}_torque'
        t_sensor.type = mujoco.mjtSensor.mjSENS_TORQUE
        t_sensor.objtype = mujoco.mjtObj.mjOBJ_SITE
        t_sensor.objname = site.name

    excluded = _rigid_cluster_exclusions(entry.parsed)
    for pair in _detect_always_on_self_collisions(entry.parsed):
        excluded.add(pair)
    for la, lb in sorted(excluded):
        child_spec.add_exclude(bodyname1=_mj_link_name(la), bodyname2=_mj_link_name(lb))
    return excluded


def _compute_root_link_pose(entry: BodyEntry) -> Tuple[np.ndarray, np.ndarray]:
    """Convert COM-frame add_body placement to root link origin pose."""
    inv_pos, inv_quat = transform_invert(
        entry.parsed.root_inertial_pos,
        entry.parsed.root_inertial_quat_xyzw,
    )
    return transform_multiply(
        entry.position,
        entry.orientation_xyzw,
        inv_pos,
        inv_quat,
    )


def _build_flexcomp_xml(
    name: str,
    cfg: dict,
    pos: Sequence[float] = (0.0, 0.0, 0.0),
    quat_wxyz: Sequence[float] = (1.0, 0.0, 0.0, 0.0),
) -> Tuple[str, bool]:
    """Build a minimal MuJoCo 4 MJCF string for a <flexcomp> deformable body."""
    flex_type = str(cfg.get('type', 'grid'))
    count = cfg.get('count', [7, 7, 1])
    spacing = cfg.get('spacing', [0.035, 0.035, 0.035])
    dim = int(cfg.get('dim', 2))
    radius = float(cfg.get('radius', 0.003))
    mass = float(cfg.get('mass', 0.10))
    damping = float(cfg.get('damping', 0.05))
    solref = cfg.get('solref', [0.02, 1.0])
    solimp = cfg.get('solimp', [0.9, 0.95, 0.001])
    selfcollide = str(cfg.get('selfcollide', 'none'))
    condim = int(cfg.get('condim', 3))
    rgba = cfg.get('rgba', [0.2, 0.5, 0.85, 1.0])

    count_str = ' '.join(str(int(v)) for v in count)
    spacing_str = ' '.join(f'{float(v):.6g}' for v in spacing)
    solref_str = ' '.join(f'{float(v):.6g}' for v in solref)
    solimp_str = ' '.join(f'{float(v):.6g}' for v in solimp)
    rgba_str = ' '.join(f'{float(v):.4g}' for v in rgba)

    uses_elasticity = cfg.get('young') is not None
    if uses_elasticity:
        young = float(cfg['young'])
        poisson = float(cfg.get('poisson', 0.3))
        thickness = cfg.get('thickness')
        thick_attr = f' thickness="{float(thickness):.6g}"' if thickness is not None else ''
        mech_tag = (
            f'<elasticity young="{young:.6g}" poisson="{poisson:.6g}"'
            f'{thick_attr} damping="{damping:.6g}"/>'
        )
    else:
        mech_tag = f'<edge equality="true" damping="{damping:.6g}" solref="{solref_str}"/>'

    pin_indices = cfg.get('pin_indices') or []
    pin_tag = (
        f'<pin id="{" ".join(str(int(i)) for i in pin_indices)}"/>'
        if pin_indices else ''
    )

    pos_str = ' '.join(f'{float(v):.6g}' for v in pos)
    quat_str = ' '.join(f'{float(v):.6g}' for v in quat_wxyz)
    xml = (
        '<mujoco><worldbody>'
        f'<flexcomp name="{name}" type="{flex_type}" count="{count_str}" '
        f'spacing="{spacing_str}" pos="{pos_str}" quat="{quat_str}" dim="{dim}" '
        f'radius="{radius:.6g}" mass="{mass:.6g}" rgba="{rgba_str}">'
        f'<contact condim="{condim}" solref="{solref_str}" solimp="{solimp_str}" '
        f'selfcollide="{selfcollide}"/>'
        f'{mech_tag}{pin_tag}'
        '</flexcomp>'
        '</worldbody></mujoco>'
    )
    return xml, uses_elasticity


def compile_scene(
    bodies: Dict[int, BodyEntry],
    attachments: Dict[int, AttachmentEntry],
    timestep: float,
    gravity: Sequence[float],
) -> Tuple[mujoco.MjModel, mujoco.MjData, Dict[int, Tuple[str, str]]]:
    """Compile all registered bodies and attachments into an MjModel/MjData."""
    world_spec = mujoco.MjSpec()
    world_spec.modelname = 'rpp_mujoco_scene'
    world_spec.option.timestep = float(timestep)
    world_spec.option.gravity = np.asarray(gravity, dtype=float).reshape(3)
    world_spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    world_spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    world_spec.option.impratio = 10.0
    world_spec.option.noslip_iterations = 0

    for body_id, entry in bodies.items():
        prefix = f'b{body_id}_'
        entry.prefix = prefix
        link_pos, link_quat_xyzw = _compute_root_link_pose(entry)
        link_quat_wxyz = xyzw_to_wxyz(link_quat_xyzw)

        flex_cfg = entry.options.get('mujoco_flexcomp')
        if isinstance(flex_cfg, dict):
            effective_flex_cfg = dict(flex_cfg)
            if entry.fix_base and not effective_flex_cfg.get('pin_indices'):
                effective_flex_cfg['pin_indices'] = [0]
            flex_name = str(effective_flex_cfg.get('name', 'flex'))
            flex_xml, uses_elasticity = _build_flexcomp_xml(
                flex_name,
                effective_flex_cfg,
                pos=entry.position,
                quat_wxyz=xyzw_to_wxyz(entry.orientation_xyzw),
            )
            if uses_elasticity and hasattr(mujoco.mjtIntegrator, 'mjINT_DISCRETE'):
                world_spec.option.integrator = mujoco.mjtIntegrator.mjINT_DISCRETE
            spacing = flex_cfg.get('spacing', [0.035, 0.035, 0.035])
            rgba = flex_cfg.get('rgba', [0.2, 0.5, 0.85, 1.0])
            entry.flex_dim = int(flex_cfg.get('dim', 2))
            entry.flex_spacing = (float(spacing[0]), float(spacing[1]), float(spacing[2]))
            entry.flex_radius = float(flex_cfg.get('radius', 0.003))
            entry.flex_rgba = (float(rgba[0]), float(rgba[1]), float(rgba[2]), float(rgba[3]))

            child_spec = mujoco.MjSpec.from_string(flex_xml)
            frame = world_spec.worldbody.add_frame()
            world_spec.attach(child_spec, prefix=prefix, frame=frame)
            continue

        if entry.parsed.is_ground_plane:
            body = world_spec.worldbody.add_body()
            body.name = f'{prefix}{entry.parsed.base_link}'
            body.pos = link_pos
            body.quat = link_quat_wxyz
            geom = body.add_geom()
            geom.name = f'{prefix}ground_geom'
            geom.type = mujoco.mjtGeom.mjGEOM_PLANE
            geom.size = np.array([0.0, 0.0, 0.05], dtype=float)
            geom.friction = np.array(DEFAULT_CONTACT_FRICTION, dtype=float)
            continue

        child_spec = mujoco.MjSpec.from_string(entry.parsed.normalized_xml)
        _configure_child_spec(child_spec, entry)

        root_body = child_spec.body(_mj_link_name(entry.parsed.base_link))
        if root_body is None:
            raise ValueError(
                f"Root link '{entry.parsed.base_link}' missing in compiled spec for '{entry.name}'"
            )
        if not entry.fix_base:
            free_jnt = root_body.add_freejoint()
            free_jnt.name = 'root_freejoint'

        frame = world_spec.worldbody.add_frame()
        frame.pos = link_pos
        frame.quat = link_quat_wxyz
        world_spec.attach(child_spec, prefix=prefix, frame=frame)

    # Apply weld equalities and inter-body collision exclusions for attachments.
    for child_id, att in attachments.items():
        parent_entry = bodies.get(att.parent_body_id)
        child_entry = bodies.get(child_id)
        if parent_entry is None or child_entry is None:
            continue
        parent_mj_body = f'{parent_entry.prefix}{_mj_link_name(att.parent_link_name)}'
        child_mj_body = f'{child_entry.prefix}{_mj_link_name(att.child_link_name)}'

        eq = world_spec.add_equality()
        eq.name = f'attach_{att.parent_body_id}_{child_id}'
        eq.type = mujoco.mjtEq.mjEQ_WELD
        eq.objtype = mujoco.mjtObj.mjOBJ_BODY
        eq.name1 = parent_mj_body
        eq.name2 = child_mj_body
        rel_quat_wxyz = xyzw_to_wxyz(att.rel_quat_xyzw)
        # MjEQ_WELD data: anchor(3), relpose_pos(3), relpose_quat_wxyz(4), torquescale(1).
        eq.data[0:3] = np.zeros(3, dtype=float)
        eq.data[3:6] = np.asarray(att.rel_pos, dtype=float)
        eq.data[6:10] = rel_quat_wxyz
        eq.data[10] = 1.0
        eq.solref = np.array([0.002, 1.0], dtype=float)
        eq.solimp = np.array([0.99, 0.999, 0.0001, 0.5, 2.0], dtype=float)

        if att.disable_collisions:
            for p_link in parent_entry.parsed.link_names:
                for c_link in child_entry.parsed.link_names:
                    world_spec.add_exclude(
                        bodyname1=f'{parent_entry.prefix}{_mj_link_name(p_link)}',
                        bodyname2=f'{child_entry.prefix}{_mj_link_name(c_link)}',
                    )

    model = world_spec.compile()
    data = mujoco.MjData(model)

    # Bind compiled IDs back to every BodyEntry and build geom->(body, link) map.
    mj_body_to_info: Dict[int, Tuple[str, str]] = {}
    for entry in bodies.values():
        entry.link_to_mj_body_id = {}
        entry.links_info_cache = None
        entry.flex_id = -1
        entry.flex_vert_adr = 0
        entry.flex_vert_num = 0
        entry.flex_vert_names = {}

        flex_cfg = entry.options.get('mujoco_flexcomp')
        if isinstance(flex_cfg, dict):
            flex_name = str(flex_cfg.get('name', 'flex'))
            fid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_FLEX, f'{entry.prefix}{flex_name}')
            if fid >= 0:
                v0 = int(model.flex_vertadr[fid])
                vn = int(model.flex_vertnum[fid])
                entry.flex_id = int(fid)
                entry.flex_vert_adr = v0
                entry.flex_vert_num = vn
                for idx in range(vn):
                    vname = f'v_{idx}'
                    entry.flex_vert_names[vname] = idx
                    mj_bid = int(model.flex_vertbodyid[v0 + idx])
                    if mj_bid > 0:
                        entry.link_to_mj_body_id[vname] = mj_bid
                        mj_body_to_info[mj_bid] = (entry.name, vname)
            entry.root_mj_body_id = next(
                (bid for bid in entry.link_to_mj_body_id.values() if bid > 0), -1
            )
            entry.flex_quat_wxyz = xyzw_to_wxyz(entry.orientation_xyzw).copy()
            entry.flex_initial_body_pos = {
                mj_bid: model.body_pos[mj_bid].copy()
                for mj_bid in entry.link_to_mj_body_id.values()
                if mj_bid > 0
            }
            entry.free_qpos_adr = -1
            entry.free_dof_adr = -1
            entry.joint_specs = []
            continue

        for link_name in entry.parsed.link_names:
            mj_name = f'{entry.prefix}{_mj_link_name(link_name)}'
            mj_bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, mj_name)
            if mj_bid >= 0:
                entry.link_to_mj_body_id[link_name] = int(mj_bid)
                mj_body_to_info[int(mj_bid)] = (entry.name, link_name)

        entry.root_mj_body_id = entry.link_to_mj_body_id.get(entry.parsed.base_link, -1)
        if entry.root_mj_body_id >= 0:
            entry.initial_root_pos = model.body_pos[entry.root_mj_body_id].copy()
            entry.initial_root_quat_wxyz = model.body_quat[entry.root_mj_body_id].copy()
        else:
            entry.initial_root_pos = None
            entry.initial_root_quat_wxyz = None
        free_jid = mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_JOINT, f'{entry.prefix}root_freejoint'
        )
        if free_jid >= 0:
            entry.free_qpos_adr = int(model.jnt_qposadr[free_jid])
            entry.free_dof_adr = int(model.jnt_dofadr[free_jid])
        else:
            entry.free_qpos_adr = -1
            entry.free_dof_adr = -1

        entry.joint_specs = []
        for jinfo in entry.parsed.movable_joints:
            mj_jid = mujoco.mj_name2id(
                model, mujoco.mjtObj.mjOBJ_JOINT, f'{entry.prefix}{jinfo.name}'
            )
            mj_aid = mujoco.mj_name2id(
                model, mujoco.mjtObj.mjOBJ_ACTUATOR, f'{entry.prefix}{jinfo.name}_act'
            )
            qadr = int(model.jnt_qposadr[mj_jid]) if mj_jid >= 0 else -1
            dadr = int(model.jnt_dofadr[mj_jid]) if mj_jid >= 0 else -1
            entry.joint_specs.append(JointActuatorSpec(
                name=jinfo.name,
                joint_type=jinfo.joint_type,
                lower=jinfo.lower,
                upper=jinfo.upper,
                effort_limit=jinfo.effort_limit,
                velocity_limit=jinfo.velocity_limit,
                mj_joint_id=int(mj_jid),
                mj_actuator_id=int(mj_aid),
                qpos_adr=qadr,
                dof_adr=dadr,
            ))

        for sensor in entry.ft_sensors.values():
            sensor.bind(model, data)

    geom_to_body_link: Dict[int, Tuple[str, str]] = {}
    for gid in range(int(model.ngeom)):
        bid = int(model.geom_bodyid[gid])
        info = mj_body_to_info.get(bid)
        if info is not None:
            geom_to_body_link[gid] = info

    mujoco.mj_forward(model, data)
    return model, data, geom_to_body_link
