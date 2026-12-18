# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""URDF kinematic chain and forward kinematics for the joint-velocity markers.

Parses the serial chain from the URDF root to an end-effector link (revolute,
continuous, prismatic and fixed joints, with mimic joints) and computes the
end-effector pose for a vector of actuated joint positions.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Dict, List, Optional, Tuple
import xml.etree.ElementTree as ET  # nosec B405: local robot model file

import numpy as np


@dataclass(frozen=True)
class JointModel:
    """One joint of the chain."""

    name: str
    joint_type: str
    axis: np.ndarray
    parent_link: str
    child_link: str
    T_origin: np.ndarray
    mimic_joint: Optional[str] = None
    mimic_multiplier: float = 1.0
    mimic_offset: float = 0.0


@dataclass(frozen=True)
class RobotModel:
    """Serial chain from the URDF root to the end-effector link."""

    joints: Tuple[JointModel, ...]
    joint_names: Tuple[str, ...]
    actuated_indices: Tuple[int, ...]
    mimic_map: Dict[int, List[Tuple[int, float, float]]]

    @property
    def n_dof(self) -> int:
        """Number of actuated joints."""
        return len(self.actuated_indices)

    @staticmethod
    def from_urdf(urdf_path: str, ee_link: str) -> "RobotModel":
        """Build the chain that ends at ``ee_link`` from a URDF file."""
        root = ET.parse(urdf_path).getroot()  # nosec B314: local robot model file
        all_joints = {}
        parent_joint_of_link = {}
        for element in root.findall("joint"):
            joint = _parse_joint(element)
            all_joints[joint.name] = joint
            parent_joint_of_link[joint.child_link] = joint.name
        names = _trace_chain(all_joints, parent_joint_of_link, ee_link)
        chain = [all_joints[name] for name in names]
        if not chain:
            raise ValueError(f"No joints lead to link '{ee_link}' in {urdf_path}")
        actuated = tuple(
            index for index, joint in enumerate(chain)
            if joint.joint_type != "fixed" and joint.mimic_joint is None
        )
        return RobotModel(
            joints=tuple(chain),
            joint_names=tuple(chain[index].name for index in actuated),
            actuated_indices=actuated,
            mimic_map=_mimic_map(chain),
        )


class KinematicChain:
    """Forward kinematics of a :class:`RobotModel`."""

    def __init__(self, model: RobotModel) -> None:
        """Allocate the expanded joint vector for ``model``."""
        self.model = model
        self._q_expanded = np.zeros(len(model.joints), dtype=np.float64)

    def fk_matrix(self, q: np.ndarray) -> np.ndarray:
        """Return the 4x4 end-effector transform for actuated positions ``q``."""
        self._expand_mimic(q)
        transform = np.eye(4, dtype=np.float64)
        for joint, q_i in zip(self.model.joints, self._q_expanded, strict=True):
            transform = (transform @ joint.T_origin) @ _joint_transform(joint, q_i)
        return transform

    def _expand_mimic(self, q: np.ndarray) -> None:
        self._q_expanded.fill(0.0)
        for column, chain_index in enumerate(self.model.actuated_indices):
            self._q_expanded[chain_index] = q[column]
        for driver, followers in self.model.mimic_map.items():
            for follower, multiplier, offset in followers:
                self._q_expanded[follower] = multiplier * self._q_expanded[driver] + offset


def _floats(text: str) -> np.ndarray:
    return np.array([float(value) for value in text.split()], dtype=np.float64)


def _parse_joint(element: ET.Element) -> JointModel:
    joint_type = element.get("type", "fixed")
    origin = element.find("origin")
    xyz = _floats(origin.get("xyz", "0 0 0")) if origin is not None else np.zeros(3)
    rpy = _floats(origin.get("rpy", "0 0 0")) if origin is not None else np.zeros(3)
    axis_element = element.find("axis")
    axis = _floats(axis_element.get("xyz", "0 0 1")) if axis_element is not None else np.array(
        [0.0, 0.0, 1.0])
    norm = np.linalg.norm(axis)
    if norm > 1e-12:
        axis = axis / norm
    mimic = element.find("mimic")
    return JointModel(
        name=element.get("name", ""),
        joint_type=joint_type,
        axis=axis,
        parent_link=_link_name(element.find("parent")),
        child_link=_link_name(element.find("child")),
        T_origin=_make_T_origin(xyz, rpy),
        mimic_joint=mimic.get("joint") if mimic is not None else None,
        mimic_multiplier=float(mimic.get("multiplier", "1.0")) if mimic is not None else 1.0,
        mimic_offset=float(mimic.get("offset", "0.0")) if mimic is not None else 0.0,
    )


def _link_name(element: Optional[ET.Element]) -> str:
    return element.get("link", "") if element is not None else ""


def _trace_chain(all_joints: Dict[str, JointModel], parent_joint_of_link: Dict[str, str],
                 ee_link: str) -> List[str]:
    chain: List[str] = []
    current = ee_link
    visited = set()
    while current in parent_joint_of_link:
        if current in visited:
            raise ValueError(f"Cycle detected at link '{current}' in URDF kinematic tree.")
        visited.add(current)
        name = parent_joint_of_link[current]
        chain.append(name)
        current = all_joints[name].parent_link
    chain.reverse()
    return chain


def _mimic_map(chain: List[JointModel]) -> Dict[int, List[Tuple[int, float, float]]]:
    index_of = {joint.name: index for index, joint in enumerate(chain)}
    mimic_map: Dict[int, List[Tuple[int, float, float]]] = {}
    for index, joint in enumerate(chain):
        if joint.mimic_joint in index_of:
            mimic_map.setdefault(index_of[joint.mimic_joint], []).append(
                (index, joint.mimic_multiplier, joint.mimic_offset))
    return mimic_map


def _make_T_origin(xyz: np.ndarray, rpy: np.ndarray) -> np.ndarray:
    transform = np.eye(4, dtype=np.float64)
    transform[:3, 3] = xyz
    transform[:3, :3] = _rpy_to_rotation(rpy)
    return transform


def _rpy_to_rotation(rpy: np.ndarray) -> np.ndarray:
    r, p, y = float(rpy[0]), float(rpy[1]), float(rpy[2])
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=np.float64,
    )


def _joint_transform(joint: JointModel, q_i: float) -> np.ndarray:
    transform = np.eye(4, dtype=np.float64)
    if joint.joint_type in ("revolute", "continuous"):
        transform[:3, :3] = _rodrigues(joint.axis, q_i)
    elif joint.joint_type == "prismatic":
        transform[:3, 3] = joint.axis * q_i
    return transform


def _rodrigues(axis: np.ndarray, angle: float) -> np.ndarray:
    sa, ca = math.sin(angle), math.cos(angle)
    omc = 1.0 - ca
    kx, ky, kz = float(axis[0]), float(axis[1]), float(axis[2])
    return np.array(
        [
            [ca + kx * kx * omc, kx * ky * omc - kz * sa, kx * kz * omc + ky * sa],
            [ky * kx * omc + kz * sa, ca + ky * ky * omc, ky * kz * omc - kx * sa],
            [kz * kx * omc - ky * sa, kz * ky * omc + kx * sa, ca + kz * kz * omc],
        ],
        dtype=np.float64,
    )
