# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Overlay geometry of the viewer, independent of the renderer.

Contact arrows start at each contact point and point along the contact normal.
Their length grows with the contact force up to a cap; their colour goes from
green (light contact) to red (at the cap). Camera frustums are drawn as eight
edges from the camera pose and intrinsics.
"""

from dataclasses import dataclass
from typing import Any, Iterable, List, Optional, Tuple

import numpy as np
import trimesh

# Distinct colours of the simulated cameras, in order of the camera list.
CAMERA_COLORS = (
    (1.0, 0.55, 0.1, 1.0),
    (0.2, 0.75, 1.0, 1.0),
    (0.85, 0.35, 1.0, 1.0),
    (0.35, 0.95, 0.4, 1.0),
    (1.0, 0.9, 0.2, 1.0),
    (1.0, 0.4, 0.45, 1.0),
)

Segment = Tuple[np.ndarray, np.ndarray]


@dataclass
class ContactArrow:
    """One contact to draw."""

    point: np.ndarray
    direction: np.ndarray
    length: float
    color: Tuple[float, float, float, float]
    force: float


@dataclass
class ContactStyle:
    """How contact forces map to arrows.

    Attributes:
        metres_per_newton: Arrow length per newton of contact force.
        min_length: Length of an arrow without force, so the contact stays visible [m].
        max_length: Arrow length cap [m].
        max_contacts: Most arrows drawn; the strongest contacts are kept.
    """

    metres_per_newton: float = 0.01
    min_length: float = 0.01
    max_length: float = 0.15
    max_contacts: int = 256


def _vec(v: Any) -> np.ndarray:
    return np.array([v.x, v.y, v.z], dtype=float)


def contact_arrows(contacts: Iterable[Any], style: ContactStyle,
                   body: Optional[str] = None) -> List[ContactArrow]:
    """Arrows of ``ContactInfo`` messages.

    Args:
        contacts: ``physics_sim_interfaces/ContactInfo`` messages (or objects with
            the same fields).
        style: Force-to-arrow mapping.
        body: Only contacts that involve this body, when given.

    Returns:
        The arrows, strongest first, at most ``style.max_contacts``.
    """
    arrows = []
    saturation = style.max_length / style.metres_per_newton if style.metres_per_newton else 1.0
    for contact in contacts:
        if body is not None and body not in (contact.body_a, contact.body_b):
            continue
        normal = _vec(contact.normal)
        norm = float(np.linalg.norm(normal))
        if norm < 1e-9:
            continue
        force = float(np.linalg.norm(_vec(contact.wrench.force)))
        length = float(np.clip(force * style.metres_per_newton, style.min_length,
                               style.max_length))
        t = float(np.clip(force / saturation, 0.0, 1.0)) if saturation > 0 else 1.0
        arrows.append(ContactArrow(point=_vec(contact.position), direction=normal / norm,
                                   length=length, color=(t, 1.0 - t, 0.1, 1.0), force=force))
    arrows.sort(key=lambda arrow: arrow.force, reverse=True)
    return arrows[:style.max_contacts]


def rotation_x_to(direction: np.ndarray) -> np.ndarray:
    """Rotation matrix that turns the x axis onto a unit direction, without roll."""
    x = np.asarray(direction, dtype=float)
    x = x / np.linalg.norm(x)
    helper = np.array([0.0, 0.0, 1.0]) if abs(x[2]) < 0.9 else np.array([0.0, 1.0, 0.0])
    y = np.cross(helper, x)
    y /= np.linalg.norm(y)
    return np.column_stack([x, y, np.cross(x, y)])


def unit_arrow_mesh(sides: int = 12, shaft_radius: float = 0.04, head_radius: float = 0.1,
                    head_length: float = 0.3) -> Tuple[np.ndarray, np.ndarray]:
    """Arrow from x=0 to x=1 along +x, radii relative to a unit length.

    Returns:
        (vertices [n, 3] float32, triangles [m, 3] uint32), outward facing.
    """
    angles = np.linspace(0.0, 2.0 * np.pi, sides, endpoint=False)
    ring = np.stack([np.zeros(sides), np.cos(angles), np.sin(angles)], axis=1)
    shaft_end = 1.0 - head_length
    rings = [ring * [0, shaft_radius, shaft_radius],
             ring * [0, shaft_radius, shaft_radius] + [shaft_end, 0, 0],
             ring * [0, head_radius, head_radius] + [shaft_end, 0, 0]]
    vertices = np.concatenate(rings + [np.array([[0.0, 0, 0], [1.0, 0, 0]])])
    base_centre, tip = 3 * sides, 3 * sides + 1
    triangles = []
    for i in range(sides):
        j = (i + 1) % sides
        shaft, head = sides, 2 * sides
        triangles += [[base_centre, j, i],
                      [i, j, shaft + j], [i, shaft + j, shaft + i],
                      [shaft + i, shaft + j, head + j], [shaft + i, head + j, head + i],
                      [head + i, head + j, tip]]
    return vertices.astype(np.float32), np.array(triangles, dtype=np.uint32)


def unit_segment_mesh() -> Tuple[np.ndarray, np.ndarray]:
    """Box from x=0 to x=1 with a unit square cross-section, for stretched line overlays.

    Returns:
        (vertices [n, 3] float32, triangles [m, 3] uint32), outward facing.
    """
    box = trimesh.creation.box(extents=[1.0, 1.0, 1.0])
    box.apply_translation([0.5, 0.0, 0.0])
    return np.asarray(box.vertices, dtype=np.float32), np.asarray(box.faces, dtype=np.uint32)


def camera_color(index: int) -> Tuple[float, float, float, float]:
    """Colour of the camera at ``index`` in the camera list."""
    return CAMERA_COLORS[index % len(CAMERA_COLORS)]


# Colours of the image edges of a frustum: red along image x, green along image y.
FRUSTUM_X_RGBA = (1.0, 0.2, 0.2, 1.0)
FRUSTUM_Y_RGBA = (0.2, 1.0, 0.35, 1.0)


def frustum_edge_axes() -> Tuple[Optional[str], ...]:
    """Image axis of each segment of ``frustum_segments`` that touches pixel (0, 0).

    Returns:
        ``'x'`` for the image edge along the image x axis that starts at pixel (0, 0),
        ``'y'`` for the image edge along the image y axis that starts there, and ``None``
        for every other segment.
    """
    return (None, None, None, None, 'x', None, None, 'y')


def frustum_segments(gl_pose: np.ndarray, width: float, height: float, fx: float, fy: float,
                     cx: float, cy: float, depth: float) -> List[Segment]:
    """Edges of a camera frustum cut at a depth, in the world frame.

    Args:
        gl_pose: Camera-to-world transform, OpenGL convention (x right, y up, looks along -z).
        width: Image width in pixels.
        height: Image height in pixels.
        fx: Focal length in pixels along x.
        fy: Focal length in pixels along y.
        cx: Principal point column in pixels.
        cy: Principal point row in pixels.
        depth: Distance of the far rectangle from the camera [m].

    Returns:
        Eight (start, end) segments: four from the camera centre to the image corners,
        then the four sides of the image rectangle.
    """
    apex = np.asarray(gl_pose[:3, 3], dtype=float)
    corners = []
    for u, v in ((0.0, 0.0), (width, 0.0), (width, height), (0.0, height)):
        local = np.array([(u - cx) / fx * depth, -(v - cy) / fy * depth, -depth, 1.0])
        corners.append((gl_pose @ local)[:3])
    return ([(apex, corner) for corner in corners]
            + [(corners[i], corners[(i + 1) % 4]) for i in range(4)])
