# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Contact wrench extraction and 6-axis force/torque sensor wrapper."""

from typing import Dict, List, Optional, Tuple

import mujoco
import numpy as np
from physics_sim_py.GenericPhysicsSimulation import GenericSimulatedFTSensor

CONTACT_FORCE_BUFFER_SIZE = 6
WORLD_FRAME_ID = 'world'


class MujocoFTSensor(GenericSimulatedFTSensor):
    """MuJoCo 6D force/torque sensor backed by native force and torque sensors."""

    def __init__(self, name: str, frame_id: str, joint_name: str, body_prefix: str) -> None:
        """Initialize sensor metadata before model compilation."""
        super().__init__(name, frame_id)
        self.data = np.zeros(6, dtype=float)
        self.joint_name = joint_name
        self.body_prefix = body_prefix
        self._mj_data: Optional[mujoco.MjData] = None
        self._force_adr: Optional[int] = None
        self._torque_adr: Optional[int] = None

    @property
    def site_name(self) -> str:
        """Return the MJCF site name for this sensor."""
        return f'{self.body_prefix}{self.name}_ft_site'

    @property
    def force_sensor_name(self) -> str:
        """Return the MJCF force sensor name."""
        return f'{self.body_prefix}{self.name}_force'

    @property
    def torque_sensor_name(self) -> str:
        """Return the MJCF torque sensor name."""
        return f'{self.body_prefix}{self.name}_torque'

    def bind(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
        """Resolve sensor addresses after compilation."""
        self._mj_data = data
        force_id = mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_SENSOR, self.force_sensor_name
        )
        torque_id = mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_SENSOR, self.torque_sensor_name
        )
        self._force_adr = int(model.sensor_adr[force_id]) if force_id >= 0 else None
        self._torque_adr = int(model.sensor_adr[torque_id]) if torque_id >= 0 else None

    def update(self) -> None:
        """Read the latest force and torque from MuJoCo sensordata."""
        if self._mj_data is None or self._force_adr is None or self._torque_adr is None:
            return
        force = self._mj_data.sensordata[self._force_adr:self._force_adr + 3]
        torque = self._mj_data.sensordata[self._torque_adr:self._torque_adr + 3]
        self.data = np.array(
            [force[0], force[1], force[2], torque[0], torque[1], torque[2]],
            dtype=float,
        )


def _resolve_contact_side(
    model: mujoco.MjModel,
    con: mujoco._structs._MjContactList,
    side: int,
    geom_to_body_link: Dict[int, Tuple[str, str]],
    flex_to_body_name: Optional[Dict[int, str]],
) -> Optional[Tuple[str, str]]:
    """Resolve one side (0 or 1) of a MuJoCo contact to (body_name, link_name)."""
    gid = int(con.geom[side])
    if gid >= 0:
        return geom_to_body_link.get(gid)
    fid = int(con.flex[side])
    if fid >= 0 and flex_to_body_name:
        body_name = flex_to_body_name.get(fid)
        if body_name is None:
            return None
        vert = int(con.vert[side])
        if vert >= 0:
            v0 = int(model.flex_vertadr[fid])
            vn = int(model.flex_vertnum[fid])
            local_v = vert - v0 if v0 <= vert < v0 + vn else vert
            return (body_name, f'v_{local_v}')
        elem = int(con.elem[side])
        if elem >= 0:
            return (body_name, f'elem_{elem}')
        return (body_name, 'flex')
    return None


def extract_contacts(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    geom_to_body_link: Dict[int, Tuple[str, str]],
    flex_to_body_name: Optional[Dict[int, str]] = None,
) -> List[dict]:
    """Extract active contacts in the GenericPhysicsSimulation schema."""
    contacts: List[dict] = []
    force_local = np.zeros(CONTACT_FORCE_BUFFER_SIZE, dtype=float)
    for idx in range(int(data.ncon)):
        con = data.contact[idx]
        info_a = _resolve_contact_side(model, con, 0, geom_to_body_link, flex_to_body_name)
        info_b = _resolve_contact_side(model, con, 1, geom_to_body_link, flex_to_body_name)
        if info_a is None or info_b is None:
            continue

        mujoco.mj_contactForce(model, data, idx, force_local)
        # con.frame rows are [normal, tangent1, tangent2] in world coordinates.
        rot_world_from_contact = np.asarray(con.frame, dtype=float).reshape(3, 3).T
        force_world = rot_world_from_contact @ force_local[:3]
        torque_world = rot_world_from_contact @ force_local[3:6]
        normal = np.asarray(con.frame[:3], dtype=float)
        position = np.asarray(con.pos, dtype=float)

        contacts.append({
            'position': position.tolist(),
            'normal': normal.tolist(),
            'force': force_world.tolist(),
            'torque': torque_world.tolist(),
            'body_a': info_a[0],
            'body_b': info_b[0],
            'link_a': info_a[1],
            'link_b': info_b[1],
            'frame_id': WORLD_FRAME_ID,
        })
    return contacts
