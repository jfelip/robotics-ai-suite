# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Simulator ground truth (poses, contacts) and body services for the checks."""

import json
from dataclasses import dataclass
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

import numpy as np

from harness.geometry import Pose, inverse, compose

LinkPoses = Dict[str, Dict[str, Pose]]   # body -> link -> world pose


@dataclass(frozen=True)
class Contact:
    """One contact of a simulation state."""

    body_a: str
    link_a: str
    body_b: str
    link_b: str
    force_n: float

    def involves(self, body: str) -> bool:
        """Whether one side is the body."""
        return body in (self.body_a, self.body_b)

    def other(self, body: str) -> Tuple[str, str]:
        """The (body, link) on the side that is not the body."""
        return (self.body_b, self.link_b) if self.body_a == body else (self.body_a, self.link_a)


@dataclass
class StateSample:
    """The parts of a SimulationState message the checks use."""

    links: LinkPoses
    contacts: List[Contact]


def compact_state(message: Any) -> StateSample:
    """StateSample of a physics_sim_interfaces/SimulationState message."""
    links: LinkPoses = {}
    for obj in message.objects:
        poses = links.setdefault(obj.name, {})
        for link in obj.links:
            p, q = link.pose.position, link.pose.orientation
            poses[link.name] = (np.array([p.x, p.y, p.z]), np.array([q.x, q.y, q.z, q.w]))
    contacts = []
    for c in message.contacts:
        f = c.wrench.force
        contacts.append(Contact(c.body_a, c.link_a, c.body_b, c.link_b,
                                float(np.sqrt(f.x * f.x + f.y * f.y + f.z * f.z))))
    return StateSample(links, contacts)


def structural(contact: Contact, body: str, pairs: Sequence[Sequence[str]]) -> bool:
    """Whether a contact is one of the cell's (robot link, other body) pairs.

    An other body of ``*`` matches every body but the robot itself, so the
    robot touching that link (a self-contact) still counts.
    """
    own_link = contact.link_a if contact.body_a == body else contact.link_b
    other = contact.other(body)[0]
    return any(own_link == link and (other == other_body or (other_body == '*' and other != body))
               for link, other_body in pairs)


def offending_contacts(samples: Iterable[Tuple[float, StateSample]], body: str,
                       min_force: float, allowed: Sequence[str] = (),
                       only: Optional[Sequence[str]] = None,
                       ignored: Sequence[Sequence[str]] = ()
                       ) -> List[Tuple[float, Contact]]:
    """Contacts of the body above min_force, with their time.

    Args:
        allowed: Bodies the body may touch.
        only: When given, only contacts with these bodies count (the body itself
            included for self-contacts).
        ignored: (link of the body, other body or ``*``) pairs that belong to
            the cell.
    """
    found = []
    for stamp, sample in samples:
        for contact in sample.contacts:
            if not contact.involves(body) or contact.force_n < min_force:
                continue
            other = contact.other(body)[0]
            if other in allowed or structural(contact, body, ignored):
                continue
            if only is not None and other not in only:
                continue
            found.append((stamp, contact))
    return found


def body_root(sample: StateSample, body: str, link: Optional[str] = None) -> Optional[Pose]:
    """World pose of a body link: the named one, or the first one the state lists."""
    poses = sample.links.get(body)
    if not poses:
        return None
    if link is not None:
        return poses.get(link)
    return next(iter(poses.values()))


def find_link(sample: StateSample, link: str) -> Optional[Pose]:
    """World pose of a link name in whichever body has it."""
    for poses in sample.links.values():
        if link in poses:
            return poses[link]
    return None


class Simulation:
    """Recorder of /physics_sim/simulation_state and the simulator's body services."""

    def __init__(self, ros: Any, namespace: str, state_topic: str, base_link: str,
                 share_dir: str) -> None:
        from physics_sim_interfaces.msg import SimulationState  # noqa: PLC0415
        from rclpy.qos import QoSProfile, ReliabilityPolicy  # noqa: PLC0415
        self._ros = ros
        self.namespace = namespace.rstrip('/')
        self.base_link = base_link
        self.share_dir = share_dir.rstrip('/')
        self.states = ros.record(state_topic, SimulationState, maxlen=40000,
                                 transform=compact_state,
                                 qos=QoSProfile(depth=10,
                                                reliability=ReliabilityPolicy.RELIABLE))

    def state(self, timeout: float = 5.0) -> StateSample:
        """The newest simulation state; raise TimeoutError if none arrives."""
        sample = self._ros.wait_for(self.states.latest, timeout)
        if sample is None:
            raise TimeoutError('no simulation state received')
        return sample

    def base_pose(self, sample: Optional[StateSample] = None) -> Pose:
        """World pose of PEG's base frame (the robot base link)."""
        pose = find_link(sample or self.state(), self.base_link)
        if pose is None:
            raise KeyError(f'{self.base_link} is not in the simulation state')
        return pose

    def in_base(self, world: Pose, sample: Optional[StateSample] = None) -> Pose:
        """A world pose expressed in the base frame."""
        return compose(inverse(self.base_pose(sample)), world)

    def to_world(self, base: Pose, sample: Optional[StateSample] = None) -> Pose:
        """A base-frame pose expressed in the world frame."""
        return compose(self.base_pose(sample), base)

    def object_pose(self, body: str, link: Optional[str] = None,
                    sample: Optional[StateSample] = None) -> Pose:
        """World pose of a body (its first or named link)."""
        pose = body_root(sample or self.state(), body, link)
        if pose is None:
            raise KeyError(f'body {body} is not in the simulation state')
        return pose

    def urdf(self, package_path: str) -> str:
        """Absolute path in the simulator container of a package-relative URDF."""
        return f'{self.share_dir}/{package_path}'

    def add_body(self, name: str, package_path: str, position: Sequence[float],
                 orientation: Sequence[float] = (0.0, 0.0, 0.0, 1.0),
                 fixed: bool = False) -> int:
        """Spawn a body in world coordinates; its body id (for remove_body)."""
        from physics_sim.srv import AddBody  # noqa: PLC0415
        request = AddBody.Request(
            name=name, urdf_file=self.urdf(package_path),
            position=[float(v) for v in position],
            orientation=[float(v) for v in orientation], joint_values=[],
            custom_options=json.dumps({}), sensors=json.dumps([]), frame_prefix='',
            fixed_base=fixed, agent=False)
        response = self._ros.call(AddBody, f'{self.namespace}/add_body', request)
        if response.body_id < 0:
            raise RuntimeError(f'add_body {name} failed: {response.response_string}')
        return int(response.body_id)

    def remove_body(self, body_id: int) -> None:
        """Remove a spawned body."""
        from physics_sim.srv import RemoveBody  # noqa: PLC0415
        self._ros.call(RemoveBody, f'{self.namespace}/remove_body',
                       RemoveBody.Request(body_id=int(body_id)))

    def set_joints(self, body_id: int, values: Sequence[float]) -> np.ndarray:
        """Set the first ``len(values)`` actuated joints of a body; the angles read back."""
        from physics_sim.srv import SetBodyJoints  # noqa: PLC0415
        response = self._ros.call(
            SetBodyJoints, f'{self.namespace}/set_body_joints',
            SetBodyJoints.Request(body_id=int(body_id), joint_indices=list(range(len(values))),
                                  joint_values=[float(v) for v in values]))
        return np.asarray(response.joint_values, dtype=float)

    def set_body_pose(self, name: str, position: Sequence[float],
                      orientation: Sequence[float]) -> None:
        """Move a body (world coordinates); raise RuntimeError when refused."""
        from physics_sim.srv import SetBodyPose  # noqa: PLC0415
        response = self._ros.call(
            SetBodyPose, f'{self.namespace}/set_body_pose',
            SetBodyPose.Request(body_name=name, position=[float(v) for v in position],
                                orientation=[float(v) for v in orientation]))
        if not response.success:
            raise RuntimeError(f'set_body_pose {name}: {response.response_string}')

    def body_speeds(self, body: str, start: float, end: float) -> np.ndarray:
        """Speeds of a body's first link between consecutive states in [start, end)."""
        poses = [(t, body_root(s, body)) for t, s in self.states.since(start, end)]
        poses = [(t, p) for t, p in poses if p is not None]
        if len(poses) < 2:
            return np.zeros(0)
        t = np.array([p[0] for p in poses])
        x = np.array([p[1][0] for p in poses])
        dt = np.diff(t)
        keep = dt > 1e-6
        return np.linalg.norm(np.diff(x, axis=0)[keep], axis=1) / dt[keep]
