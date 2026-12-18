# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Camera frames rigidly mounted on links that the simulation state poses.

A camera on a robot link takes its pose from the same ``SimulationState`` the
robot is drawn from, so the camera and the robot it sees never come from
different instants, as they can with a TF lookup.
"""

from typing import Dict, Iterable, List, Optional, Set, Tuple
import xml.etree.ElementTree as ET  # nosec B405: local robot or scene model files

import numpy as np
from psv_core.collision_geometry import origin_to_matrix
from psv_core.render_backends.utils import pose_to_matrix

# child link -> (parent link, joint type, parent-to-child transform)
JointTree = Dict[str, Tuple[str, str, np.ndarray]]


def parse_joint_tree(urdf_path: str) -> Tuple[JointTree, Set[str]]:
    """The joints of a URDF by child link, and its link names."""
    root = ET.parse(urdf_path).getroot()  # nosec B314: local robot or scene model file
    tree = {}
    for joint in root.findall('joint'):
        parent, child = joint.find('parent'), joint.find('child')
        if parent is None or child is None:
            continue
        tree[child.get('link')] = (parent.get('link'), joint.get('type', ''),
                                   origin_to_matrix(joint.find('origin')))
    return tree, {link.get('name') for link in root.findall('link')}


def fixed_ancestors(tree: JointTree, links: Set[str], frame: str
                    ) -> List[Tuple[str, np.ndarray]]:
    """The frame and the links it hangs from through fixed joints, nearest first.

    Returns:
        ``(link, link-to-frame transform)`` pairs; empty when the URDF has no
        such frame.
    """
    if frame not in links:
        return []
    chain = [(frame, np.eye(4))]
    offset = np.eye(4)
    link = frame
    while link in tree and tree[link][1] == 'fixed':
        parent, _, origin = tree[link]
        offset = origin @ offset
        chain.append((parent, offset))
        link = parent
    return chain


class CameraMounts:
    """Poses of the cameras mounted on posed links, from the simulation state."""

    def __init__(self) -> None:
        self._mounts: Dict[str, Tuple[str, str, np.ndarray]] = {}
        self._links: Dict[str, Set[str]] = {}
        self._poses: Dict[Tuple[str, str], Tuple[Tuple[float, ...], Tuple[float, ...]]] = {}

    def add_body(self, body: str, urdf_path: str, posed_links: Iterable[str],
                 frames: Dict[str, str]) -> None:
        """Mount the cameras whose frame hangs from a posed link of a new body.

        Args:
            body: Body name in the simulation state.
            urdf_path: URDF of the body; a body without one mounts nothing.
            posed_links: Links of the body that the simulation state poses.
            frames: ``{camera: frame_id}``; cameras mounted already are kept.
        """
        pending = {camera: frame for camera, frame in frames.items()
                   if camera not in self._mounts}
        if not pending or not urdf_path:
            return
        try:
            tree, links = parse_joint_tree(urdf_path)
        except (OSError, ET.ParseError):
            return
        posed = set(posed_links)
        for camera, frame in pending.items():
            for link, offset in fixed_ancestors(tree, links, frame):
                if link in posed:
                    self._mounts[camera] = (body, link, offset)
                    self._links.setdefault(body, set()).add(link)
                    break

    def remove_body(self, body: str) -> None:
        """Forget the cameras mounted on a body that left the scene."""
        self._mounts = {camera: mount for camera, mount in self._mounts.items()
                        if mount[0] != body}
        self._links.pop(body, None)
        self._poses = {key: pose for key, pose in self._poses.items() if key[0] != body}

    def links_of(self, body: str) -> Set[str]:
        """Links of a body that carry a camera."""
        return self._links.get(body, set())

    def set_link_pose(self, body: str, link: str, position: Tuple[float, ...],
                      orientation: Tuple[float, ...]) -> None:
        """Keep the pose of a camera-carrying link (xyzw quaternion)."""
        self._poses[(body, link)] = (tuple(position), tuple(orientation))

    def pose(self, camera: str) -> Optional[np.ndarray]:
        """Camera-to-world pose of the frame, ROS convention.

        Returns:
            None when the camera is not mounted or its link has no pose yet.
        """
        mount = self._mounts.get(camera)
        if mount is None:
            return None
        body, link, offset = mount
        pose = self._poses.get((body, link))
        if pose is None:
            return None
        return pose_to_matrix(*pose) @ offset
