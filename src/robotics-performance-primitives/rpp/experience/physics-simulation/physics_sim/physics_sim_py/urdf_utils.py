# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""
Consolidated URDF parsing and manipulation utilities.

All ``urdf_parser_py`` usage and URDF XML manipulation for the
``physics_sim`` package is centralised here so that:

* ``urdf_parser_py`` warnings are handled in a single place,
* URDF extension stripping (``<mujoco>``, ``<contact>``) is consistent,
* callers don't need to worry about import guards or stderr redirection.
"""

from __future__ import annotations

import hashlib
import io
import math
import os
import re
import sys
import tempfile
import textwrap
import xml.etree.ElementTree as ET
from typing import Any, Dict, List, Optional, Set, Tuple

import numpy as np

# ---------------------------------------------------------------------------
# Known URDF extension tags (handled elsewhere, safe to silence)
# ---------------------------------------------------------------------------
# Tags that ``urdf_parser_py`` does not recognise but are consumed by
# other parts of the pipeline (MuJoCo compiler directives, PyBullet
# contact parameters, ROS 2 control blocks, Gazebo extensions, etc.).
_KNOWN_EXTENSION_TAGS: Set[str] = {
    "mujoco",
    "contact",
    "ros2_control",
    "gazebo",
    "transmission",
    "sensor",
    "self_collide",
    "kp",
    "kd",
    "maxContacts",
    "maxVel",
    "minDepth",
    "mu1",
    "mu2",
}


def parse_fixed_joint_transforms(
    urdf_path: str, prefix: str = ''
) -> List[Tuple[str, str, List[float], List[float]]]:
    """Return prefixed fixed-joint transforms from a URDF.

    Args:
        urdf_path: Path to the expanded URDF.
        prefix: Prefix applied to parent and child frame names.

    Returns:
        Parent, child, translation, and quaternion for each fixed joint.
    """
    root = ET.parse(urdf_path).getroot()  # nosec B314: local robot or scene model file, not untrusted input
    transforms = []
    for joint in root.findall('joint[@type="fixed"]'):
        parent = joint.find('parent')
        child = joint.find('child')
        if parent is None or child is None:
            continue

        origin = joint.find('origin')
        xyz = [0.0, 0.0, 0.0]
        rpy = [0.0, 0.0, 0.0]
        if origin is not None:
            xyz_values = origin.get('xyz', '0 0 0').split()
            rpy_values = origin.get('rpy', '0 0 0').split()
            xyz = [float(value) for value in xyz_values]
            rpy = [float(value) for value in rpy_values]

        roll, pitch, yaw = rpy
        cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
        cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
        cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
        quaternion = [
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy,
        ]
        transforms.append((
            f'{prefix}{parent.get("link")}',
            f'{prefix}{child.get("link")}',
            xyz,
            quaternion,
        ))
    return transforms


# ---------------------------------------------------------------------------
# Filtered URDF parsing  (single point for all urdf_parser_py calls)
# ---------------------------------------------------------------------------

def _parse_urdf_filtered(urdf_path: str):
    """Parse a URDF via ``urdf_parser_py``, filtering stderr warnings.

    ``urdf_parser_py`` writes *Unknown tag: <tagname>* messages directly
    to ``sys.stderr`` for any XML element it does not understand.  We
    intercept stderr during parsing and:

    * **Discard** warnings about tags listed in ``_KNOWN_EXTENSION_TAGS``
      (these are handled by other parts of the pipeline).
    * **Re-print** any remaining warnings so genuinely unexpected tags
      are still visible to the developer.

    Returns:
        A ``urdf_parser_py.urdf.URDF`` robot object.

    Raises:
        Whatever ``URDF.from_xml_file`` raises on malformed input.
    """
    from urdf_parser_py.urdf import URDF

    captured = io.StringIO()
    prev_stderr = sys.stderr
    sys.stderr = captured
    try:
        robot = URDF.from_xml_file(urdf_path)
    finally:
        sys.stderr = prev_stderr

    # Filter captured warnings
    for line in captured.getvalue().splitlines():
        stripped = line.strip()
        if not stripped:
            continue
        # urdf_parser_py format: "Unknown tag: <tagname>"
        if stripped.startswith("Unknown tag:"):
            tag = stripped.split(":", 1)[1].strip()
            if tag.lower() in _KNOWN_EXTENSION_TAGS:
                continue
        # Re-print anything we don't recognise
        print(stripped, file=sys.stderr)

    return robot


# ---------------------------------------------------------------------------
# Package / file URI resolution
# ---------------------------------------------------------------------------

def resolve_package_path(path: str) -> str:
    """Resolve ``package://`` and ``file://`` URIs to absolute paths."""
    if path.startswith("package://"):
        parts = path.split("/")
        package_name = parts[2]
        relative_path = "/".join(parts[3:])
        try:
            from ament_index_python.packages import get_package_share_directory
            package_path = get_package_share_directory(package_name)
            return os.path.join(package_path, relative_path)
        except Exception as exc:
            print(f"Error resolving package path {path}: {exc}")
            return path
    elif path.startswith("file://"):
        return path[7:]
    return path


# ---------------------------------------------------------------------------
# URDF string manipulation
# ---------------------------------------------------------------------------

def inject_mujoco_compiler(urdf_str: str, **attrs) -> str:
    """Inject / replace ``<mujoco><compiler .../></mujoco>`` in a URDF string.

    MuJoCo recognises a ``<mujoco>`` element inside ``<robot>`` as a hook
    for compiler directives.  If the URDF already contains such a block we
    replace it entirely so that our pipeline-required flags (like
    ``fusestatic``) always take precedence.

    We also strip ``<contact>`` elements inside ``<link>`` blocks (a
    PyBullet-only extension) to suppress MuJoCo "Unknown tag" warnings.
    """
    # Remove any existing <mujoco>...</mujoco> block inside <robot>
    urdf_str = re.sub(r'<mujoco>.*?</mujoco>\s*', '', urdf_str, flags=re.DOTALL)
    # Remove <contact>...</contact> blocks inside <link> (PyBullet extension)
    urdf_str = re.sub(r'<contact>.*?</contact>\s*', '', urdf_str, flags=re.DOTALL)
    attrs_str = ' '.join(f'{k}="{v}"' for k, v in attrs.items())
    tag = f'<mujoco><compiler {attrs_str}/></mujoco>'
    return urdf_str.replace('</robot>', f'{tag}</robot>')


def read_urdf_string(urdf_path: str) -> str:
    """Read a URDF file and return its contents as a string."""
    with open(urdf_path, 'r') as f:
        return f.read()


# ---------------------------------------------------------------------------
# URDF query helpers  (built on _parse_urdf_filtered)
# ---------------------------------------------------------------------------

def parse_joint_names(urdf_path: str) -> List[str]:
    """Return names of actuable (non-fixed) joints from a URDF file."""
    joint_names: List[str] = []
    try:
        robot = _parse_urdf_filtered(urdf_path)
        for joint in robot.joints:
            if joint.type in ("revolute", "prismatic", "continuous"):
                joint_names.append(joint.name)
    except Exception as exc:
        print(f"Failed to parse URDF joints: {exc}")
    return joint_names


def parse_mimic_joints_from_urdf(urdf_path: str | None) -> Dict[str, Dict[str, float | str]]:
    """Parse mimic joint relationships from a URDF file.

    Returns a dict mapping mimic joint names to their parent joint name,
    multiplier and offset.
    """
    if urdf_path is None:
        return {}

    mimic_joints: Dict[str, Dict[str, float | str]] = {}
    try:
        root = ET.parse(urdf_path).getroot()  # nosec B314: local robot or scene model file, not untrusted input
        for joint_elem in root.iter("joint"):
            mimic_elem = joint_elem.find("mimic")
            if mimic_elem is None:
                continue
            joint_name = joint_elem.get("name")
            parent_joint = mimic_elem.get("joint")
            if not joint_name or not parent_joint:
                continue
            mimic_joints[joint_name] = {
                "parent": parent_joint,
                "multiplier": float(mimic_elem.get("multiplier", "1.0")),
                "offset": float(mimic_elem.get("offset", "0.0")),
            }
    except Exception as exc:
        print(f"Failed to parse URDF mimic joints: {exc}")
    return mimic_joints


def build_local_mimic_joint_map(joint_names: List[str], urdf_path: str | None) -> Dict[int, Dict[str, float | int]]:
    """Build a local mimic-joint map for a backend's exposed joint list.

    The returned dict maps follower indices in ``joint_names`` to
    ``{"parent_idx": int, "multiplier": float, "offset": float}``.
    Joints not exposed by the backend are skipped.
    """
    mimic_info = parse_mimic_joints_from_urdf(urdf_path)
    if not mimic_info:
        return {}

    name_to_local_idx = {joint_name: idx for idx, joint_name in enumerate(joint_names)}
    mimic_map: Dict[int, Dict[str, float | int]] = {}
    for child_name, info in mimic_info.items():
        child_idx = name_to_local_idx.get(child_name)
        parent_idx = name_to_local_idx.get(str(info["parent"]))
        if child_idx is None or parent_idx is None:
            continue
        mimic_map[child_idx] = {
            "parent_idx": parent_idx,
            "multiplier": float(info["multiplier"]),
            "offset": float(info["offset"]),
        }
    return mimic_map


def parse_root_link_name(urdf_path: str) -> str:
    """Get the name of the root link from a URDF file.

    Falls back to ``"base_link"`` on error.
    """
    try:
        robot = _parse_urdf_filtered(urdf_path)
        return robot.get_root()
    except Exception as exc:
        print(f"Failed to parse URDF root link: {exc}")
        return "base_link"


def parse_visual_info(urdf_path: str) -> List[Dict[str, Any]]:
    """Parse a URDF and extract visual geometry for each link.

    Returns a list of dicts with keys: ``link_name``, ``mesh_path``,
    ``scale``, ``visual_offset_position``, ``visual_offset_orientation``.
    """
    try:
        import transforms3d as tf3d
    except ImportError:
        tf3d = None

    from urdf_parser_py.urdf import Box, Cylinder, Mesh, Sphere

    visual_info: List[Dict[str, Any]] = []
    urdf_dir = os.path.dirname(os.path.abspath(urdf_path))
    try:
        robot = _parse_urdf_filtered(urdf_path)
        for link in robot.links:
            if link.visual:
                visuals = link.visual if isinstance(link.visual, list) else [link.visual]
                for visual in visuals:
                    origin_xyz = [0.0, 0.0, 0.0]
                    origin_quat = [0.0, 0.0, 0.0, 1.0]
                    if visual.origin:
                        if visual.origin.xyz:
                            origin_xyz = list(visual.origin.xyz)
                        if visual.origin.rpy and tf3d is not None:
                            mat = tf3d.euler.euler2mat(
                                visual.origin.rpy[0],
                                visual.origin.rpy[1],
                                visual.origin.rpy[2],
                            )
                            quat = tf3d.quaternions.mat2quat(mat)  # w, x, y, z
                            origin_quat = [quat[1], quat[2], quat[3], quat[0]]

                    geom = visual.geometry
                    if isinstance(geom, Mesh):
                        mesh_path = resolve_package_path(geom.filename)
                        if (mesh_path
                                and not os.path.isabs(mesh_path)
                                and not mesh_path.startswith(("file://", "package://"))):
                            mesh_path = os.path.join(urdf_dir, mesh_path)
                        if mesh_path and not mesh_path.startswith("file://"):
                            mesh_path = "file://" + mesh_path
                        scale = geom.scale if geom.scale else [1.0, 1.0, 1.0]
                        visual_info.append({
                            'link_name': link.name,
                            'mesh_path': mesh_path,
                            'scale': scale,
                            'visual_offset_position': origin_xyz,
                            'visual_offset_orientation': origin_quat,
                        })
                    elif isinstance(geom, Box):
                        visual_info.append({
                            'link_name': link.name,
                            'mesh_path': "primitive:box",
                            'scale': geom.size,
                            'visual_offset_position': origin_xyz,
                            'visual_offset_orientation': origin_quat,
                        })
                    elif isinstance(geom, Sphere):
                        visual_info.append({
                            'link_name': link.name,
                            'mesh_path': "primitive:sphere",
                            'scale': [float(geom.radius), 0.0, 0.0],
                            'visual_offset_position': origin_xyz,
                            'visual_offset_orientation': origin_quat,
                        })
                    elif isinstance(geom, Cylinder):
                        visual_info.append({
                            'link_name': link.name,
                            'mesh_path': "primitive:cylinder",
                            'scale': [geom.radius, geom.radius, geom.length],
                            'visual_offset_position': origin_xyz,
                            'visual_offset_orientation': origin_quat,
                        })
    except Exception as exc:
        print(f"Failed to parse URDF for visual info: {exc}")

    return visual_info


def parse_effort_limits(urdf_path: str) -> Dict[str, float]:
    """Return a ``{joint_name: effort}`` dict from a URDF file.

    Parses ``<joint><limit effort="..."/>`` elements.  Joints without an
    explicit effort attribute are omitted from the result.
    """
    with open(urdf_path, 'r') as f:
        urdf_str = f.read()

    effort_map: Dict[str, float] = {}
    limit_pattern = re.compile(r'<limit\s[^>]*effort=["\']([^"\']+)["\']')

    parts = urdf_str.split('<joint ')
    for part in parts[1:]:
        jmatch = re.match(r'[^>]*name=["\']([^"\']+)["\']', part)
        if not jmatch:
            continue
        jname = jmatch.group(1)
        block_end = part.find('</joint>')
        block = part[:block_end] if block_end >= 0 else part[:2000]
        lmatch = limit_pattern.search(block)
        if lmatch:
            try:
                effort_map[jname] = float(lmatch.group(1))
            except ValueError:
                pass
    return effort_map


def compute_collision_exclusion_pairs(urdf_path: str) -> List[Tuple[str, str]]:
    """Compute pairs of links whose collisions should be excluded.

    The algorithm walks the URDF kinematic tree and identifies:

    1. **Parent-child** pairs (MuJoCo already filters these via
       ``filterparent="true"``, but including them is harmless and makes
       the list self-contained).
    2. **Sibling** pairs -- links that share a common parent.
    3. **Fixed-joint fused groups** -- links connected by fixed joints are
       effectively rigidly attached; all intra-group pairs are excluded.
    4. **Near-neighbour** pairs -- any link directly connected to a
       fused-group member is excluded against *every* member of that group.

    Returns:
        Sorted list of ``(link_a, link_b)`` tuples (alphabetically ordered
        within each pair and across the list) with no duplicates.
    """
    robot = _parse_urdf_filtered(urdf_path)

    # Build parent map and joint-type map
    parent_of: Dict[str, str] = {}
    joint_type_of: Dict[str, str] = {}
    children_of: Dict[str, List[str]] = {}

    for joint in robot.joints:
        parent_of[joint.child] = joint.parent
        joint_type_of[joint.child] = joint.type
        children_of.setdefault(joint.parent, []).append(joint.child)

    # 1. Fixed-joint fused groups via union-find
    uf_parent: Dict[str, str] = {}

    def _find(x: str) -> str:
        while uf_parent.get(x, x) != x:
            uf_parent[x] = uf_parent.get(uf_parent[x], uf_parent[x])
            x = uf_parent[x]
        return x

    def _union(a: str, b: str) -> None:
        ra, rb = _find(a), _find(b)
        if ra != rb:
            uf_parent[ra] = rb

    for link_name, jtype in joint_type_of.items():
        if jtype == "fixed":
            _union(link_name, parent_of[link_name])

    # Collect groups
    groups: Dict[str, Set[str]] = {}
    all_links = set(parent_of.keys()) | set(children_of.keys())
    for link in all_links:
        root = _find(link)
        groups.setdefault(root, set()).add(link)

    pairs: Set[Tuple[str, str]] = set()

    def _add(a: str, b: str) -> None:
        if a != b:
            pairs.add(tuple(sorted((a, b))))

    # 2. Intra-group pairs (fixed-joint fused groups)
    for members in groups.values():
        members_list = sorted(members)
        for i in range(len(members_list)):
            for j in range(i + 1, len(members_list)):
                _add(members_list[i], members_list[j])

    # 3. Sibling pairs (children of same parent)
    for sibs in children_of.values():
        if len(sibs) < 2:
            continue
        for i in range(len(sibs)):
            for j in range(i + 1, len(sibs)):
                _add(sibs[i], sibs[j])

    # 4. Near-neighbour: for each fused group with >1 member, exclude
    #    every non-member neighbour against every group member.
    for members in groups.values():
        if len(members) < 2:
            continue
        neighbours: Set[str] = set()
        for m in members:
            p = parent_of.get(m)
            if p and p not in members:
                neighbours.add(p)
            for c in children_of.get(m, []):
                if c not in members:
                    neighbours.add(c)
        for n in neighbours:
            for m in members:
                _add(n, m)

    return sorted(pairs)


# ---------------------------------------------------------------------------
# Mesh asset collection  (follows URDF → OBJ → MTL → texture chains)
# ---------------------------------------------------------------------------

def _parse_obj_material_chain(
    obj_bytes: bytes,
    obj_dir: str,
) -> Optional[Dict[str, Any]]:
    """Parse an OBJ file's material chain and return material info.

    Follows ``mtllib`` → ``.mtl`` → ``map_Kd`` (diffuse texture) and
    returns a dict with:

    * ``rgba``  -- ``(r, g, b, 1.0)`` from the first ``Kd`` line, or None.
    * ``texture_file`` -- basename of the diffuse texture image, or None.
    * ``_extra_assets`` -- ``{filename: bytes}`` for the .mtl and texture
      files that need to be in the assets dict (internal, stripped before
      returning from the caller).
    """
    try:
        obj_text = obj_bytes.decode('utf-8', errors='replace')
    except Exception:
        return None

    mtl_match = re.search(r'^mtllib\s+(.+)$', obj_text, re.MULTILINE)
    if not mtl_match:
        return None

    mtl_filename = mtl_match.group(1).strip()
    mtl_path = os.path.join(obj_dir, mtl_filename)
    if not os.path.isfile(mtl_path):
        return None

    with open(mtl_path, 'rb') as f:
        mtl_bytes = f.read()

    extra_assets = {os.path.basename(mtl_path): mtl_bytes}

    try:
        mtl_text = mtl_bytes.decode('utf-8', errors='replace')
    except Exception:
        return None

    result: Dict[str, Any] = {'_extra_assets': extra_assets}

    kd_match = re.search(
        r'^Kd\s+([\d.]+)\s+([\d.]+)\s+([\d.]+)', mtl_text, re.MULTILINE)
    if kd_match:
        result['rgba'] = (float(kd_match.group(1)),
                          float(kd_match.group(2)),
                          float(kd_match.group(3)), 1.0)

    tex_match = re.search(r'^map_Kd\s+(.+)$', mtl_text, re.MULTILINE)
    if tex_match:
        tex_filename = tex_match.group(1).strip()
        tex_path = os.path.join(obj_dir, tex_filename)
        if os.path.isfile(tex_path):
            tex_basename = os.path.basename(tex_path)
            result['texture_file'] = tex_basename
            with open(tex_path, 'rb') as f:
                extra_assets[tex_basename] = f.read()

    if 'rgba' not in result and 'texture_file' not in result:
        return None
    return result


def collect_urdf_mesh_assets(
    urdf_path: str,
) -> Tuple[Dict[str, bytes], Dict[str, Dict[str, Any]]]:
    """Collect mesh files referenced by a URDF, plus their .mtl and textures.

    MuJoCo's URDF compiler strips directory components from mesh filenames
    and resolves them by basename only.  This function reads every
    ``<mesh filename="..."/>`` reference, resolves its absolute path,
    loads the file content, and returns:

    * ``assets``  -- ``{basename: bytes}`` mapping suitable for
      ``mujoco.MjModel.from_xml_string(assets=...)``.  This now also
      includes ``.mtl`` and image files referenced from ``.obj`` meshes.
    * ``obj_material_map`` -- ``{obj_basename: material_info}`` where
      *material_info* is a dict with optional keys ``rgba`` (4-tuple) and
      ``texture_file`` (basename of a diffuse texture image that is also
      present in *assets*).
    """
    with open(urdf_path, 'r') as f:
        urdf_str = f.read()

    mesh_paths = re.findall(r'filename=["\']([^"\']+)["\']', urdf_str)
    urdf_dir = os.path.dirname(os.path.abspath(urdf_path))
    assets: Dict[str, bytes] = {}
    obj_material_map: Dict[str, Dict[str, Any]] = {}

    for mp in mesh_paths:
        resolved = mp
        if mp.startswith("package://"):
            resolved = resolve_package_path(mp)
        elif not os.path.isabs(mp):
            resolved = os.path.join(urdf_dir, mp)

        basename = os.path.basename(resolved)
        if basename in assets:
            continue
        if not os.path.isfile(resolved):
            continue
        with open(resolved, 'rb') as f:
            assets[basename] = f.read()

        if basename.lower().endswith('.obj'):
            mat_info = _parse_obj_material_chain(
                assets[basename], os.path.dirname(resolved))
            if mat_info:
                obj_material_map[basename] = mat_info
                for extra_name, extra_bytes in mat_info.get(
                        '_extra_assets', {}).items():
                    assets[extra_name] = extra_bytes
                mat_info.pop('_extra_assets', None)

    return assets, obj_material_map


# ---------------------------------------------------------------------------
# Floating-base URDF rewriting
# ---------------------------------------------------------------------------

def maybe_make_floating_urdf(
    urdf_path: str,
    *,
    allow_multiple_world_fixed_joints: bool = False,
    cache_dir: Optional[str] = None,
) -> str:
    """Return a URDF path that is safe for a floating base.

    Many Bullet-oriented URDFs include a dummy ``<link name="world"/>`` and
    one (or more) fixed joints from ``world`` to the actual base link.
    Even if a physics backend is configured for a free base, that structure
    anchors the model.

    When possible, this function strips the ``world`` link and its fixed
    joints, caches the rewritten URDF, and returns the cached path.

    Returns:
        Path to a cached rewritten URDF if rewritten, else the original path.
    """
    rewritten, _warning = maybe_make_floating_urdf_with_report(
        urdf_path,
        allow_multiple_world_fixed_joints=allow_multiple_world_fixed_joints,
        cache_dir=cache_dir,
    )
    return rewritten


def maybe_make_floating_urdf_with_report(
    urdf_path: str,
    *,
    allow_multiple_world_fixed_joints: bool = False,
    cache_dir: Optional[str] = None,
) -> Tuple[str, Optional[str]]:
    """Like :func:`maybe_make_floating_urdf` but returns a warning message.

    Returns:
        ``(urdf_path_to_load, warning_message_or_none)``
    """
    if not urdf_path or not os.path.isfile(urdf_path):
        return urdf_path, None

    try:
        with open(urdf_path, "rb") as f:
            data = f.read()
    except Exception:
        return urdf_path, None

    cache_key = hashlib.sha256(data).hexdigest()[:20]
    if cache_dir is None:
        cache_dir = os.path.join(tempfile.gettempdir(), "physics_sim_urdf_cache")

    out_path = os.path.join(cache_dir, f"{cache_key}.floating.urdf")
    if os.path.isfile(out_path):
        warning = (
            "Floating-base requested (fixed_base=false), and URDF contains a "
            "'world' link fixed to the model root. Using a rewritten URDF with "
            "the 'world' anchor removed to allow the body to float."
        )
        return out_path, warning

    try:
        root = ET.fromstring(data)  # nosec B314: local robot or scene model file, not untrusted input
    except Exception:
        return urdf_path, None

    if root.tag != "robot":
        return urdf_path, None

    world_links = [
        elem for elem in root.findall("link") if elem.get("name") == "world"
    ]
    if not world_links:
        return urdf_path, None

    world_fixed_joints: List[ET.Element] = []
    children: List[str] = []
    for joint in root.findall("joint"):
        if joint.get("type") != "fixed":
            continue
        parent = joint.find("parent")
        child = joint.find("child")
        if parent is None or child is None:
            continue
        if parent.get("link") == "world" and child.get("link"):
            world_fixed_joints.append(joint)
            children.append(child.get("link"))

    if not world_fixed_joints:
        return urdf_path, None

    if (not allow_multiple_world_fixed_joints) and len(world_fixed_joints) != 1:
        return urdf_path, None

    for joint in world_fixed_joints:
        try:
            root.remove(joint)
        except ValueError:
            pass

    for w in world_links:
        try:
            root.remove(w)
        except ValueError:
            pass

    try:
        os.makedirs(cache_dir, exist_ok=True)
        ET.ElementTree(root).write(out_path, encoding="utf-8", xml_declaration=True)
        child_str = children[0] if len(children) == 1 else ", ".join(children)
        warning = (
            "Floating-base requested (fixed_base=false), but URDF defines a "
            f"dummy 'world' link with a fixed joint world -> {child_str}. "
            "Removing the 'world' anchor to allow the body to float."
        )
        return out_path, warning
    except Exception:
        return urdf_path, None


# ---------------------------------------------------------------------------
# Root-link query (lightweight, no urdf_parser_py)
# ---------------------------------------------------------------------------

def get_root_link_from_xml(urdf_path: str) -> Optional[str]:
    """Get the root link name using raw XML parsing (no ``urdf_parser_py``).

    The root link is any link that is never a ``<child>`` of a joint.
    """
    if not urdf_path or not os.path.isfile(urdf_path):
        return None

    try:
        with open(urdf_path, "rb") as f:
            data = f.read()
        root = ET.fromstring(data)  # nosec B314: local robot or scene model file, not untrusted input
    except Exception:
        return None

    if root.tag != "robot":
        return None

    links = set(
        link.get("name") for link in root.findall("link") if link.get("name")
    )
    child_links: Set[str] = set()
    for joint in root.findall("joint"):
        child = joint.find("child")
        if child is not None and child.get("link"):
            child_links.add(child.get("link"))

    root_links = links - child_links

    if len(root_links) == 1:
        return root_links.pop()
    elif "world" in root_links:
        return "world"
    elif root_links:
        return root_links.pop()
    return None


# ---------------------------------------------------------------------------
# ros2_control parsing (lightweight, no urdf_parser_py)
# ---------------------------------------------------------------------------

def _text_or_none(elem: Optional[ET.Element]) -> Optional[str]:
    if elem is None or elem.text is None:
        return None
    s = elem.text.strip()
    return s if s else None


def _parse_bool(v: str) -> bool:
    return v.strip().lower() in ("1", "true", "yes", "on")


def _coerce_scalar(v: str) -> Any:
    v = v.strip()
    if v == "":
        return v
    try:
        if "." in v or "e" in v.lower():
            return float(v)
        return int(v)
    except Exception:
        if v.lower() in ("true", "false", "yes", "no", "on", "off", "1", "0"):
            return _parse_bool(v)
        return v


def _read_params_from_children(parent: ET.Element) -> Dict[str, Any]:
    params: Dict[str, Any] = {}
    for child in list(parent):
        if child.tag == "param":
            name = child.attrib.get("name")
            value = child.attrib.get("value")
            if name and value is not None:
                params[name] = _coerce_scalar(value)
        else:
            t = _text_or_none(child)
            if t is not None:
                params[child.tag] = _coerce_scalar(t)
    return params


def parse_holonomic_base_config(urdf_path: str) -> Optional[Dict[str, Any]]:
    """Parse holonomic base controller config from a URDF.

    Looks for a ``<ros2_control><hardware><plugin>`` block whose plugin
    is ``physics_sim/HolonomicWrenchBase`` or ``physics_sim/HolonomicBase``.
    """
    try:
        tree = ET.parse(urdf_path)  # nosec B314: local robot or scene model file, not untrusted input
    except Exception:
        return None

    root = tree.getroot()
    for r2c in root.findall("ros2_control"):
        hw = r2c.find("hardware")
        if hw is None:
            continue
        plugin = _text_or_none(hw.find("plugin"))
        if plugin is None:
            continue
        if plugin.strip() not in (
            "physics_sim/HolonomicWrenchBase",
            "physics_sim/HolonomicBase",
        ):
            continue
        params = _read_params_from_children(hw)
        params["type"] = "holonomic_wrench"
        return params
    return None
