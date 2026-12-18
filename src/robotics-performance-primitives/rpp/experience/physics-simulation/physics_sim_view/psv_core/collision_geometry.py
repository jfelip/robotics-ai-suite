# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Collision geometry of URDF links, as trimesh meshes with their link-frame offsets.

Shared by the web viewer and the render-engine viewer. The meshes are the URDF
``<collision>`` elements; a physics engine can simulate a simplified shape (for
example the convex hull of a mesh on a moving body).
"""

import os
from typing import Dict, List, Optional, Sequence
import xml.etree.ElementTree as ET  # nosec B405: local robot or scene model files

import numpy as np
from psv_core.render_backends.utils import resolve_package_path
import trimesh


def rpy_to_matrix(rpy: Sequence[float]) -> np.ndarray:
    """Rotation matrix of URDF roll, pitch, yaw (fixed axes X, then Y, then Z)."""
    roll, pitch, yaw = (float(v) for v in rpy)
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def origin_to_matrix(origin_el: Optional[ET.Element]) -> np.ndarray:
    """4x4 transform of a URDF ``<origin>`` element; identity when it is missing."""
    transform = np.eye(4)
    if origin_el is not None:
        transform[:3, 3] = [float(v) for v in origin_el.get('xyz', '0 0 0').split()]
        transform[:3, :3] = rpy_to_matrix(origin_el.get('rpy', '0 0 0').split())
    return transform


def _resolve_mesh_path(filename: str, urdf_path: str) -> Optional[str]:
    resolved = resolve_package_path(filename)
    # resolve_package_path returns non-package URIs unchanged; try the URDF directory.
    if not resolved or not os.path.isabs(resolved) or not os.path.exists(resolved):
        candidate = os.path.join(os.path.dirname(urdf_path), filename)
        if os.path.exists(candidate):
            resolved = candidate
    return resolved if resolved and os.path.exists(resolved) else None


def geometry_to_trimesh(geom_el: ET.Element, urdf_path: str) -> Optional[trimesh.Trimesh]:
    """Mesh of a URDF ``<geometry>`` element, or None when it cannot be built."""
    mesh_el = geom_el.find('mesh')
    if mesh_el is not None:
        resolved = _resolve_mesh_path(mesh_el.get('filename', ''), urdf_path)
        if resolved is None:
            return None
        try:
            loaded = trimesh.load(resolved, force='mesh')
            if isinstance(loaded, trimesh.Scene):
                loaded = loaded.to_geometry() if loaded.geometry else None
            if loaded is not None:
                loaded.apply_scale([float(v) for v in mesh_el.get('scale', '1 1 1').split()])
            return loaded
        except Exception as exc:  # trimesh raises many types for broken files
            print(f'[CollisionGeometry] mesh load failed ({resolved}): {exc}')
            return None

    box_el = geom_el.find('box')
    if box_el is not None:
        size = [float(v) for v in box_el.get('size', '1 1 1').split()]
        return trimesh.creation.box(extents=size)

    cyl_el = geom_el.find('cylinder')
    if cyl_el is not None:
        return trimesh.creation.cylinder(radius=float(cyl_el.get('radius', '0.5')),
                                         height=float(cyl_el.get('length', '1.0')))

    sph_el = geom_el.find('sphere')
    if sph_el is not None:
        return trimesh.creation.icosphere(radius=float(sph_el.get('radius', '0.5')))
    return None


def parse_collision_geometry(urdf_path: str) -> Dict[str, List[dict]]:
    """Collision meshes of every link of a URDF file.

    Args:
        urdf_path: URDF file on disk.

    Returns:
        ``{link_name: [{'mesh': trimesh.Trimesh, 'offset_T': 4x4 link-to-shape}]}``;
        links without collision geometry are left out, and an unreadable file
        gives an empty dict.
    """
    if not urdf_path or not os.path.exists(urdf_path):
        return {}
    try:
        root = ET.parse(urdf_path).getroot()  # nosec B314: local robot or scene model file
    except ET.ParseError as exc:
        print(f'[CollisionGeometry] Failed to parse URDF {urdf_path}: {exc}')
        return {}

    shapes: Dict[str, List[dict]] = {}
    for link_el in root.findall('.//link'):
        entries = []
        for col_el in link_el.findall('collision'):
            geom_el = col_el.find('geometry')
            if geom_el is None:
                continue
            mesh = geometry_to_trimesh(geom_el, urdf_path)
            if mesh is not None:
                entries.append({'mesh': mesh, 'offset_T': origin_to_matrix(col_el.find('origin'))})
        if entries:
            shapes[link_el.get('name', '')] = entries
    return shapes
