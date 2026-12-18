# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""MuJoCo 4 implementation of the GenericPhysicsSimulation contract."""

import copy
from typing import Dict, List, Optional, Sequence, Tuple

import mujoco
import numpy as np
from physics_sim_py.GenericPhysicsSimulation import GenericPhysicsSimulation

from .attachments import (
    attachments_equal,
    make_attachment_entry,
    restore_body_states,
    snapshot_body_states,
)
from .contact_forces import extract_contacts, MujocoFTSensor
from .control_mode import (
    advance_step_controllers,
    apply_body_motor_damping,
    apply_joint_command,
    BodyControlState,
    build_body_control_state,
    reset_body_actuators,
)
from .math_utils import (
    normalize_quat_xyzw,
    quat_conjugate_xyzw,
    quat_rotate_xyzw,
    transform_invert,
    transform_multiply,
    wxyz_to_xyzw,
    xyzw_to_wxyz,
)
from .spec_builder import (
    AttachmentEntry,
    BodyEntry,
    compile_scene,
    parse_urdf_metadata,
)
from .viewer_bridge import MujocoViewerBridge

DEFAULT_GRAVITY = (0.0, 0.0, -9.81)
SUPPORTED_SENSOR_TYPES = ('6d_force_torque',)


class PhysicsSimulationMujoco(GenericPhysicsSimulation):
    """MuJoCo 4 physics backend implementing GenericPhysicsSimulation."""

    def __init__(
        self, timestep: float, use_gui: bool = False, n_substeps: int = 1
    ) -> None:
        """Initialize an empty MuJoCo simulation scene."""
        super().__init__(timestep)
        self.t = 0.0
        self.use_gui = bool(use_gui)
        self.n_substeps = max(1, int(n_substeps))
        self.supported_sensor_types = list(SUPPORTED_SENSOR_TYPES)
        self._gravity = np.array(DEFAULT_GRAVITY, dtype=float)
        self._next_body_id = 0
        self._bodies: Dict[int, BodyEntry] = {}
        self._body_controls: Dict[int, BodyControlState] = {}
        self._attachments: Dict[int, AttachmentEntry] = {}
        self._model: Optional[mujoco.MjModel] = None
        self._data: Optional[mujoco.MjData] = None
        self._geom_to_body_link: Dict[int, Tuple[str, str]] = {}
        self._dirty = True
        self._saved_state: Optional[dict] = None
        self._viewer = MujocoViewerBridge(use_gui)

    @property
    def requires_build(self) -> bool:
        """Return True because MuJoCo compiles all bodies into one MjModel on build()."""
        return True

    def _require_body(self, body_id: int) -> BodyEntry:
        entry = self._bodies.get(body_id)
        if entry is None:
            raise KeyError(f'Unknown body_id: {body_id}')
        return entry

    def _ensure_built(self) -> Tuple[mujoco.MjModel, mujoco.MjData]:
        if self._dirty or self._model is None or self._data is None:
            self.build()
        assert self._model is not None and self._data is not None
        return self._model, self._data

    def build(self) -> None:
        """Compile all added bodies and attachments into MjModel and MjData."""
        self._model, self._data, self._geom_to_body_link = compile_scene(
            self._bodies,
            self._attachments,
            self.timestep / float(self.n_substeps),
            self._gravity,
        )
        self._dirty = False

        # Rebuild control states and apply configured initial joint positions.
        for body_id, entry in self._bodies.items():
            body_ctrl = build_body_control_state(entry.joint_specs, entry.options)
            self._body_controls[body_id] = body_ctrl
            apply_body_motor_damping(self._model, body_ctrl)
            if entry.initial_joint_values:
                for local_idx, val in entry.initial_joint_values.items():
                    if 0 <= local_idx < len(entry.joint_specs):
                        qadr = entry.joint_specs[local_idx].qpos_adr
                        if qadr >= 0:
                            self._data.qpos[qadr] = float(val)

        mujoco.mj_forward(self._model, self._data)
        self._viewer.attach(self._model, self._data)

    def _rebuild_preserving_state(self) -> None:
        """Recompile the scene after a topology change while keeping state."""
        snapshot = None
        if self._model is not None and self._data is not None and not self._dirty:
            snapshot = snapshot_body_states(
                self._bodies, self._model, self._data, self._body_controls
            )
        self.build()
        if snapshot is not None and self._model is not None and self._data is not None:
            restore_body_states(
                self._bodies,
                self._model,
                self._data,
                snapshot,
                self._body_controls,
            )

    def reset(self) -> None:
        """Reset simulation time and state to initial conditions."""
        if self._bodies:
            model, data = self._ensure_built()
            for entry in self._bodies.values():
                if entry.flex_id >= 0:
                    entry.flex_quat_wxyz = xyzw_to_wxyz(entry.orientation_xyzw).copy()
                    for mj_bid, init_pos in entry.flex_initial_body_pos.items():
                        model.body_pos[mj_bid] = init_pos
                elif (
                    entry.free_qpos_adr < 0
                    and entry.root_mj_body_id >= 0
                    and entry.initial_root_pos is not None
                    and entry.initial_root_quat_wxyz is not None
                ):
                    model.body_pos[entry.root_mj_body_id] = entry.initial_root_pos
                    model.body_quat[entry.root_mj_body_id] = entry.initial_root_quat_wxyz
            mujoco.mj_resetData(model, data)
            for entry in self._bodies.values():
                if entry.initial_joint_values:
                    for local_idx, val in entry.initial_joint_values.items():
                        if 0 <= local_idx < len(entry.joint_specs):
                            qadr = entry.joint_specs[local_idx].qpos_adr
                            if qadr >= 0:
                                data.qpos[qadr] = float(val)
            for ctrl in self._body_controls.values():
                ctrl.clear_refs()
                ctrl.last_command_mode.clear()
                reset_body_actuators(model, data, ctrl)
            mujoco.mj_forward(model, data)
            self._viewer.sync()
        self.t = 0.0

    def step(self) -> None:
        """Advance the MuJoCo simulation by one physics timestep."""
        model, data = self._ensure_built()
        for ctrl in self._body_controls.values():
            advance_step_controllers(model, data, ctrl, self.timestep)
        for _ in range(self.n_substeps):
            mujoco.mj_step(model, data)
        # Clear single-step external drag forces (matches PyBullet applyExternalForce).
        if model.nbody > 0:
            data.xfrc_applied[:] = 0.0
        self.t += self.timestep
        self._viewer.sync()

    def set_gravity(self, gx: float, gy: float, gz: float) -> None:
        """Set world gravity vector."""
        self._gravity = np.array([float(gx), float(gy), float(gz)], dtype=float)
        if self._model is not None:
            self._model.opt.gravity[:] = self._gravity

    def add_body(
        self,
        name: str,
        urdf_path: str,
        position: Sequence[float] = (0, 0, 0),
        orientation: Sequence[float] = (0, 0, 0, 1),
        fix_base: bool = False,
        agent: bool = False,
        options: Optional[dict] = None,
        sensors: Optional[List[dict]] = None,
        original_urdf_path: Optional[str] = None,
    ) -> int:
        """Register a body from URDF and return its integer body ID."""
        body_id = self._next_body_id
        self._next_body_id += 1

        parsed = parse_urdf_metadata(urdf_path, original_urdf_path=original_urdf_path)
        pos_arr = np.asarray(position, dtype=float).reshape(3)
        orn_arr = normalize_quat_xyzw(orientation)
        opts = dict(options) if options else {}

        entry = BodyEntry(
            body_id=body_id,
            name=name,
            parsed=parsed,
            position=pos_arr,
            orientation_xyzw=orn_arr,
            fix_base=bool(fix_base),
            agent=bool(agent),
            options=opts,
            prefix=f'b{body_id}_',
        )

        # Populate joint metadata immediately so PhysicsSimulationROS can build
        # subscribers and mimic maps before build() runs.
        joint_names = [j.name for j in parsed.movable_joints]
        if joint_names:
            self.body_joint_names[body_id] = joint_names
            name_to_idx = {jname: idx for idx, jname in enumerate(joint_names)}
            mimic_map: Dict[int, dict] = {}
            for idx, jinfo in enumerate(parsed.movable_joints):
                if jinfo.mimic_parent and jinfo.mimic_parent in name_to_idx:
                    mimic_map[idx] = {
                        'parent_idx': name_to_idx[jinfo.mimic_parent],
                        'multiplier': jinfo.mimic_multiplier,
                        'offset': jinfo.mimic_offset,
                    }
            self.body_joint_mimic_map[body_id] = mimic_map

        if sensors:
            for sensor in sensors:
                if sensor.get('type') != '6d_force_torque':
                    continue
                ft_sensor = MujocoFTSensor(
                    name=sensor['name'],
                    frame_id=sensor['frame_id'],
                    joint_name=sensor['joint'],
                    body_prefix=entry.prefix,
                )
                entry.ft_sensors[sensor['name']] = ft_sensor
            if entry.ft_sensors:
                self.body_ft_sensors[body_id] = dict(entry.ft_sensors)

        already_built = self._model is not None and not self._dirty
        self._bodies[body_id] = entry
        if already_built:
            # Runtime body spawn after scene bring-up: recompile preserving state.
            self._rebuild_preserving_state()
        else:
            self._dirty = True
        return body_id

    def remove_body(self, body_id: int) -> None:
        """Remove a body and any attachments involving it."""
        self._require_body(body_id)
        for child_id in [
            cid for cid, att in self._attachments.items()
            if cid == body_id or att.parent_body_id == body_id
        ]:
            del self._attachments[child_id]

        snapshot = None
        if self._model is not None and self._data is not None and not self._dirty:
            snapshot = snapshot_body_states(
                self._bodies, self._model, self._data, self._body_controls
            )
            snapshot.pop(body_id, None)

        del self._bodies[body_id]
        self._body_controls.pop(body_id, None)
        self.body_states.pop(body_id, None)
        self.body_joint_states.pop(body_id, None)
        self.body_joint_names.pop(body_id, None)
        self.body_joint_mimic_map.pop(body_id, None)
        self.body_ft_sensors.pop(body_id, None)

        if self._bodies and snapshot is not None:
            self.build()
            assert self._model is not None and self._data is not None
            restore_body_states(
                self._bodies,
                self._model,
                self._data,
                snapshot,
                self._body_controls,
            )
        else:
            self._dirty = True

    def set_body_pose(
        self,
        body_id: int,
        position: Sequence[float],
        orientation: Sequence[float] = (0, 0, 0, 1),
        vel: Sequence[float] = (0, 0, 0),
    ) -> None:
        """Teleport a body's base link origin frame to (position, orientation)."""
        entry = self._require_body(body_id)
        model, data = self._ensure_built()
        pos = np.asarray(position, dtype=float).reshape(3)
        quat_wxyz = xyzw_to_wxyz(orientation)
        vel_arr = np.asarray(vel, dtype=float).reshape(3)

        if entry.flex_id >= 0:
            flex_cfg = entry.options.get('mujoco_flexcomp') or {}
            has_pinned = (
                bool(flex_cfg.get('pin_indices'))
                or len(entry.link_to_mj_body_id) < entry.flex_vert_num
                or any(
                    bid <= 0 or int(model.body_jntnum[bid]) == 0
                    for bid in entry.link_to_mj_body_id.values()
                )
            )
            if has_pinned:
                raise ValueError(
                    f"set_body_pose() is not supported for flex body '{entry.name}' "
                    'with pinned vertices.'
                )
            cur_quat_wxyz = (
                entry.flex_quat_wxyz
                if entry.flex_quat_wxyz is not None
                else np.array([1.0, 0.0, 0.0, 0.0], dtype=float)
            )
            rot_target = np.zeros(9, dtype=float)
            rot_cur = np.zeros(9, dtype=float)
            mujoco.mju_quat2Mat(rot_target, quat_wxyz)
            mujoco.mju_quat2Mat(rot_cur, cur_quat_wxyz)
            rot_rel = rot_target.reshape(3, 3) @ rot_cur.reshape(3, 3).T
            v0 = entry.flex_vert_adr
            anchor = (
                np.mean(
                    data.flexvert_xpos[v0:v0 + entry.flex_vert_num], axis=0
                ).astype(float)
                if entry.flex_vert_num > 0
                else np.zeros(3, dtype=float)
            )
            for mj_bid in entry.link_to_mj_body_id.values():
                cur_pos = np.asarray(data.xpos[mj_bid], dtype=float)
                target_pos = pos + rot_rel @ (cur_pos - anchor)
                delta = target_pos - cur_pos
                jnt_adr = int(model.body_jntadr[mj_bid])
                jnt_num = int(model.body_jntnum[mj_bid])
                if jnt_adr >= 0 and jnt_num == 3:
                    for axis_idx in range(3):
                        jid = jnt_adr + axis_idx
                        axis_w = np.asarray(data.xaxis[jid], dtype=float)
                        data.qpos[int(model.jnt_qposadr[jid])] += float(
                            np.dot(delta, axis_w)
                        )
                        data.qvel[int(model.jnt_dofadr[jid])] = float(
                            np.dot(vel_arr, axis_w)
                        )
                else:
                    model.body_pos[mj_bid] = target_pos
            entry.flex_quat_wxyz = quat_wxyz.copy()
        elif entry.free_qpos_adr >= 0:
            data.qpos[entry.free_qpos_adr:entry.free_qpos_adr + 3] = pos
            data.qpos[entry.free_qpos_adr + 3:entry.free_qpos_adr + 7] = quat_wxyz
            data.qvel[entry.free_dof_adr:entry.free_dof_adr + 3] = vel_arr
            data.qvel[entry.free_dof_adr + 3:entry.free_dof_adr + 6] = 0.0
        elif entry.root_mj_body_id >= 0:
            model.body_pos[entry.root_mj_body_id] = pos
            model.body_quat[entry.root_mj_body_id] = quat_wxyz
        mujoco.mj_forward(model, data)

    def set_body_joints(
        self,
        body_id: int,
        joint_indices: Sequence[int],
        joint_values: Sequence[float],
    ) -> None:
        """Teleport articulated joints to given positions with zero velocity."""
        entry = self._require_body(body_id)
        if self._dirty or self._model is None or self._data is None:
            for idx, val in zip(joint_indices, joint_values):
                entry.initial_joint_values[int(idx)] = float(val)
            return

        ctrl = self._body_controls.get(body_id)
        if ctrl is not None:
            ctrl.clear_refs(joint_indices)
        for idx, val in zip(joint_indices, joint_values):
            local_idx = int(idx)
            if 0 <= local_idx < len(entry.joint_specs):
                spec = entry.joint_specs[local_idx]
                if spec.qpos_adr >= 0:
                    self._data.qpos[spec.qpos_adr] = float(val)
                if spec.dof_adr >= 0:
                    self._data.qvel[spec.dof_adr] = 0.0
        mujoco.mj_forward(self._model, self._data)

    def get_body_joints(
        self,
        body_id: int,
        joint_indices: Sequence[int],
    ) -> List[float]:
        """Return joint positions for the requested joint indices."""
        entry = self._require_body(body_id)
        _, data = self._ensure_built()
        positions: List[float] = []
        for idx in joint_indices:
            local_idx = int(idx)
            if 0 <= local_idx < len(entry.joint_specs):
                spec = entry.joint_specs[local_idx]
                positions.append(float(data.qpos[spec.qpos_adr]))
        return positions

    def set_body_joints_control_command(
        self,
        body_id: int,
        joint_indices: Optional[Sequence[int]],
        cmd: Optional[Sequence[float]],
        cmd_type: str,
    ) -> None:
        """Apply a joint position, velocity, or effort command."""
        entry = self._require_body(body_id)
        model, data = self._ensure_built()
        ctrl = self._body_controls[body_id]
        indices = (
            list(range(len(entry.joint_specs)))
            if joint_indices is None
            else [int(i) for i in joint_indices]
        )
        if cmd is None:
            ctrl.clear_refs(indices)
            apply_joint_command(
                model, data, ctrl, indices, [0.0] * len(indices), 'joint_vel', self.timestep
            )
            return
        apply_joint_command(model, data, ctrl, indices, cmd, cmd_type, self.timestep)

    def set_joint_command(
        self,
        body_id: int,
        joint_indices: Sequence[int],
        cmd: Sequence[float],
        cmd_type: str,
    ) -> None:
        """Alias for set_body_joints_control_command."""
        self.set_body_joints_control_command(body_id, joint_indices, cmd, cmd_type)

    def set_body_joint_cmd(
        self,
        body_id: int,
        joint_indices: Sequence[int],
        cmd: Sequence[float],
        cmd_type: str,
    ) -> None:
        """Alias for set_body_joints_control_command."""
        self.set_body_joints_control_command(body_id, joint_indices, cmd, cmd_type)

    def set_body_color(self, body_id: int, rgba: Sequence[float]) -> None:
        """Set visual RGBA color on geoms belonging to body_id."""
        entry = self._require_body(body_id)
        if self._model is None or self._dirty:
            return
        rgba_arr = np.asarray(rgba, dtype=float).reshape(4)
        mj_body_ids = set(entry.link_to_mj_body_id.values())
        for gid in range(int(self._model.ngeom)):
            if int(self._model.geom_bodyid[gid]) in mj_body_ids:
                self._model.geom_rgba[gid] = rgba_arr

    def get_body_base_frame(self, body_id: int) -> str:
        """Return the URDF root link name for body_id."""
        return self._require_body(body_id).parsed.base_link

    def get_body_visual_transform(self, body_id: int) -> np.ndarray:
        """Return base visual transform relative to the base COM frame."""
        entry = self._require_body(body_id)
        inv_pos, inv_quat = transform_invert(
            entry.parsed.root_inertial_pos,
            entry.parsed.root_inertial_quat_xyzw,
        )
        pos, quat = transform_multiply(
            inv_pos,
            inv_quat,
            entry.parsed.visual_origin_pos,
            entry.parsed.visual_origin_quat_xyzw,
        )
        return np.concatenate((pos, quat))

    def get_body_collision_transform(self, body_id: int) -> np.ndarray:
        """Return base collision transform relative to the base COM frame."""
        entry = self._require_body(body_id)
        inv_pos, inv_quat = transform_invert(
            entry.parsed.root_inertial_pos,
            entry.parsed.root_inertial_quat_xyzw,
        )
        pos, quat = transform_multiply(
            inv_pos,
            inv_quat,
            entry.parsed.collision_origin_pos,
            entry.parsed.collision_origin_quat_xyzw,
        )
        return np.concatenate((pos, quat))

    def get_body_marker_resources(
        self, body_id: int
    ) -> Tuple[Optional[bytes], Optional[bytes]]:
        """Return (visual_mesh_bytes, collision_mesh_bytes) for debug markers."""
        entry = self._require_body(body_id)
        return entry.parsed.visual_mesh_path, entry.parsed.collision_mesh_path

    def get_body_link_poses(self, body_id: int) -> Dict[str, List[float]]:
        """Return world poses [x, y, z, qx, qy, qz, qw] of all link origins."""
        entry = self._require_body(body_id)
        _, data = self._ensure_built()
        poses: Dict[str, List[float]] = {}
        if entry.flex_id >= 0:
            v0 = entry.flex_vert_adr
            for idx in range(entry.flex_vert_num):
                pos = data.flexvert_xpos[v0 + idx]
                poses[f'v_{idx}'] = [
                    float(pos[0]), float(pos[1]), float(pos[2]),
                    0.0, 0.0, 0.0, 1.0,
                ]
            return poses
        for link_name, mj_bid in entry.link_to_mj_body_id.items():
            pos = data.xpos[mj_bid]
            quat = wxyz_to_xyzw(data.xquat[mj_bid])
            poses[link_name] = [
                float(pos[0]), float(pos[1]), float(pos[2]),
                float(quat[0]), float(quat[1]), float(quat[2]), float(quat[3]),
            ]
        return poses

    def get_links_info(self, body_id: int) -> List[dict]:
        """Return per-link visual info with current link-origin world poses."""
        entry = self._require_body(body_id)
        _, data = self._ensure_built()

        if entry.flex_id >= 0:
            if entry.links_info_cache is None:
                sx, sy, sz = entry.flex_spacing
                if entry.flex_dim == 2:
                    mesh_path = 'primitive:box'
                    scale = [sx * 0.95, sy * 0.95, max(2.0 * entry.flex_radius, 0.005)]
                else:
                    mesh_path = 'primitive:sphere'
                    diam = max(min(sx, sy, sz) * 0.9, 2.0 * entry.flex_radius)
                    scale = [diam, diam, diam]
                entry.links_info_cache = [
                    {
                        '_flex_v_idx': entry.flex_vert_adr + idx,
                        'name': f'v_{idx}',
                        'scale': list(scale),
                        'mesh_path': mesh_path,
                        'material_color': list(entry.flex_rgba),
                        'visual_offset_position': [0.0, 0.0, 0.0],
                        'visual_offset_orientation': [0.0, 0.0, 0.0, 1.0],
                        'position': (0.0, 0.0, 0.0),
                        'orientation': (0.0, 0.0, 0.0, 1.0),
                    }
                    for idx in range(entry.flex_vert_num)
                ]
            for item in entry.links_info_cache:
                pos = data.flexvert_xpos[item['_flex_v_idx']]
                item['position'] = (float(pos[0]), float(pos[1]), float(pos[2]))
                item['orientation'] = (0.0, 0.0, 0.0, 1.0)
            return entry.links_info_cache

        if entry.links_info_cache is None:
            cache: List[dict] = []
            for vis in entry.parsed.visual_info:
                link_name = vis.get('link_name', '')
                mj_bid = entry.link_to_mj_body_id.get(link_name)
                if mj_bid is None:
                    continue
                cache.append({
                    '_mj_body_id': mj_bid,
                    'name': link_name,
                    'scale': vis.get('scale', [1.0, 1.0, 1.0]),
                    'mesh_path': vis.get('mesh_path', ''),
                    'visual_offset_position': vis.get(
                        'visual_offset_position', [0.0, 0.0, 0.0]
                    ),
                    'visual_offset_orientation': vis.get(
                        'visual_offset_orientation', [0.0, 0.0, 0.0, 1.0]
                    ),
                    'position': (0.0, 0.0, 0.0),
                    'orientation': (0.0, 0.0, 0.0, 1.0),
                })
            entry.links_info_cache = cache

        for item in entry.links_info_cache:
            mj_bid = item['_mj_body_id']
            pos = data.xpos[mj_bid]
            quat = wxyz_to_xyzw(data.xquat[mj_bid])
            item['position'] = (float(pos[0]), float(pos[1]), float(pos[2]))
            item['orientation'] = (
                float(quat[0]), float(quat[1]), float(quat[2]), float(quat[3])
            )
        return entry.links_info_cache

    def update_body_states(self) -> None:
        """Refresh body_states, body_joint_states, and F/T sensors."""
        _, data = self._ensure_built()
        for body_id, entry in self._bodies.items():
            # state[0] = base COM pose, state[1..n] = child link COM poses.
            states: List[np.ndarray] = []
            if entry.flex_id >= 0:
                for idx in range(entry.flex_vert_num):
                    pos = np.asarray(
                        data.flexvert_xpos[entry.flex_vert_adr + idx], dtype=float
                    )
                    states.append(
                        np.concatenate((pos, np.array([0.0, 0.0, 0.0, 1.0], dtype=float)))
                    )
            else:
                for link_name in entry.parsed.link_names:
                    mj_bid = entry.link_to_mj_body_id.get(link_name)
                    if mj_bid is None:
                        continue
                    pos = np.asarray(data.xipos[mj_bid], dtype=float)
                    quat = wxyz_to_xyzw(data.xiquat[mj_bid])
                    states.append(np.concatenate((pos, quat)))
            self.body_states[body_id] = states

            if entry.joint_specs:
                names = [spec.name for spec in entry.joint_specs]
                pos_list = [float(data.qpos[spec.qpos_adr]) for spec in entry.joint_specs]
                vel_list = [float(data.qvel[spec.dof_adr]) for spec in entry.joint_specs]
                eff_list = [
                    float(data.actuator_force[spec.mj_actuator_id])
                    if spec.mj_actuator_id >= 0 else 0.0
                    for spec in entry.joint_specs
                ]
                self.body_joint_states[body_id] = {
                    'names': names,
                    'pos': pos_list,
                    'vel': vel_list,
                    'eff': eff_list,
                }
            else:
                self.body_joint_states[body_id] = None

            for sensor in entry.ft_sensors.values():
                sensor.update()

    def get_contacts(self) -> List[dict]:
        """Return active contacts with world-frame force and torque."""
        model, data = self._ensure_built()
        flex_to_body_name = {
            entry.flex_id: entry.name
            for entry in self._bodies.values()
            if entry.flex_id >= 0
        }
        return extract_contacts(
            model, data, self._geom_to_body_link, flex_to_body_name=flex_to_body_name
        )

    def _resolve_flex_vertex(
        self, entry: BodyEntry, link_name: str
    ) -> Tuple[str, int]:
        """Resolve a flex vertex link name to (resolved_name, global_vertex_index)."""
        resolved = link_name if link_name else 'v_0'
        idx = entry.flex_vert_names.get(resolved)
        if idx is None:
            raise ValueError(
                f"Unknown flex vertex '{link_name}' on body '{entry.name}' (id={entry.body_id})"
            )
        return resolved, entry.flex_vert_adr + idx

    def _require_link_mj_body_id(
        self, body_id: int, link_name: str
    ) -> Tuple[mujoco.MjModel, mujoco.MjData, int]:
        """Resolve a body and link name to its MuJoCo body ID or raise ValueError."""
        entry = self._bodies.get(body_id)
        if entry is None:
            raise ValueError(f'Unknown body_id: {body_id}')
        model, data = self._ensure_built()
        resolved_link = link_name if link_name else entry.parsed.base_link
        mj_bid = entry.link_to_mj_body_id.get(resolved_link)
        if mj_bid is None or mj_bid <= 0:
            raise ValueError(
                f"Unknown link '{link_name}' on body '{entry.name}' (id={body_id})"
            )
        return model, data, mj_bid

    def get_link_pose(
        self, body_id: int, link_name: str
    ) -> Tuple[np.ndarray, np.ndarray]:
        """Return (position, quaternion_xyzw) of a link's URDF origin frame."""
        entry = self._bodies.get(body_id)
        if entry is None:
            raise ValueError(f'Unknown body_id: {body_id}')
        model, data = self._ensure_built()
        if entry.flex_id >= 0:
            _, v_idx = self._resolve_flex_vertex(entry, link_name)
            pos = np.asarray(data.flexvert_xpos[v_idx], dtype=float).copy()
            mj_bid = int(model.flex_vertbodyid[v_idx])
            if mj_bid > 0:
                quat = wxyz_to_xyzw(data.xquat[mj_bid])
            else:
                q_wxyz = (
                    entry.flex_quat_wxyz
                    if entry.flex_quat_wxyz is not None
                    else np.array([1.0, 0.0, 0.0, 0.0], dtype=float)
                )
                quat = wxyz_to_xyzw(q_wxyz)
            return pos, quat
        _, _, mj_bid = self._require_link_mj_body_id(body_id, link_name)
        pos = np.asarray(data.xpos[mj_bid], dtype=float).copy()
        quat = wxyz_to_xyzw(data.xquat[mj_bid])
        return pos, quat

    def get_link_subtree_mass(self, body_id: int, link_name: str) -> float:
        """Return total mass of link_name and all descendant links in kg."""
        entry = self._bodies.get(body_id)
        if entry is None:
            raise ValueError(f'Unknown body_id: {body_id}')
        model, _ = self._ensure_built()
        if entry.flex_id >= 0:
            _, v_idx = self._resolve_flex_vertex(entry, link_name)
            mj_bid = int(model.flex_vertbodyid[v_idx])
            if mj_bid <= 0:
                return 0.0
            return float(model.body_subtreemass[mj_bid])
        _, _, mj_bid = self._require_link_mj_body_id(body_id, link_name)
        return float(model.body_subtreemass[mj_bid])

    def apply_external_force(
        self,
        body_id: int,
        link_name: str,
        force: Sequence[float],
        point: Sequence[float],
    ) -> None:
        """Apply a world-frame force [N] at a world-frame point for one step."""
        entry = self._bodies.get(body_id)
        if entry is None:
            raise ValueError(f'Unknown body_id: {body_id}')
        model, data = self._ensure_built()
        if entry.flex_id >= 0:
            resolved, v_idx = self._resolve_flex_vertex(entry, link_name)
            mj_bid = int(model.flex_vertbodyid[v_idx])
            if mj_bid <= 0:
                raise ValueError(
                    f"Cannot apply external force to pinned flex vertex '{resolved}' "
                    f"on body '{entry.name}'"
                )
        else:
            _, _, mj_bid = self._require_link_mj_body_id(body_id, link_name)
        force_vec = np.asarray(force, dtype=float).reshape(3)
        point_vec = np.asarray(point, dtype=float).reshape(3)
        lever = point_vec - np.asarray(data.xipos[mj_bid], dtype=float)
        torque_vec = np.cross(lever, force_vec)
        data.xfrc_applied[mj_bid, 0:3] += force_vec
        data.xfrc_applied[mj_bid, 3:6] += torque_vec

    def attach_body(
        self,
        parent_body_id: int,
        parent_link_name: str,
        child_body_id: int,
        child_link_name: str = '',
        disable_collisions: bool = True,
        max_force: Optional[float] = None,
    ) -> None:
        """Rigidly weld a child link to a parent link at their current pose."""
        parent_entry = self._bodies.get(parent_body_id)
        if parent_entry is None:
            raise ValueError(f'Unknown parent body_id: {parent_body_id}')
        child_entry = self._bodies.get(child_body_id)
        if child_entry is None:
            raise ValueError(f'Unknown child body_id: {child_body_id}')
        if parent_body_id == child_body_id:
            raise ValueError('Cannot attach a body to itself.')
        if child_body_id in self._attachments:
            raise ValueError(f"Body '{child_entry.name}' is already attached.")
        if max_force is not None:
            max_force_val = float(max_force)
            if not np.isfinite(max_force_val) or max_force_val < 0.0:
                raise ValueError('max_force must be a positive finite number or None.')
            if max_force_val > 0.0:
                raise ValueError(
                    'MuJoCo weld attachments do not support a finite max_force limit.'
                )

        _, data = self._ensure_built()
        self._attachments[child_body_id] = make_attachment_entry(
            parent_entry,
            parent_link_name,
            child_entry,
            child_link_name,
            data,
            disable_collisions=bool(disable_collisions),
        )
        self._rebuild_preserving_state()

    def detach_body(self, child_body_id: int) -> bool:
        """Remove a weld attachment on child_body_id."""
        if child_body_id not in self._attachments:
            return False
        del self._attachments[child_body_id]
        self._rebuild_preserving_state()
        return True

    def save_state(self) -> None:
        """Snapshot the current simulation state in memory."""
        model, data = self._ensure_built()
        self._saved_state = {
            't': float(self.t),
            'bodies': snapshot_body_states(
                self._bodies, model, data, self._body_controls
            ),
            'attachments': copy.deepcopy(self._attachments),
            'body_ids': set(self._bodies.keys()),
        }

    def load_state(self) -> None:
        """Restore the previously saved simulation state by stable body IDs."""
        if self._saved_state is None:
            return
        saved_attachments = {
            cid: copy.deepcopy(att)
            for cid, att in self._saved_state['attachments'].items()
            if cid in self._bodies and att.parent_body_id in self._bodies
        }
        if not attachments_equal(saved_attachments, self._attachments):
            self._attachments = saved_attachments
            self._rebuild_preserving_state()
        model, data = self._ensure_built()
        restore_body_states(
            self._bodies,
            model,
            data,
            self._saved_state['bodies'],
            self._body_controls,
        )
        self.t = float(self._saved_state['t'])
        self._viewer.sync()

    def get_body_base_pose(self, body_id: int) -> Tuple[np.ndarray, np.ndarray]:
        """Return (pos, quat_xyzw) of the body base COM frame in world coordinates."""
        entry = self._require_body(body_id)
        _, data = self._ensure_built()
        if entry.flex_id >= 0 and entry.flex_vert_num > 0:
            v0 = entry.flex_vert_adr
            pos = np.mean(
                data.flexvert_xpos[v0:v0 + entry.flex_vert_num], axis=0
            ).astype(float)
            q_wxyz = (
                entry.flex_quat_wxyz
                if entry.flex_quat_wxyz is not None
                else np.array([1.0, 0.0, 0.0, 0.0], dtype=float)
            )
            return pos, wxyz_to_xyzw(q_wxyz)
        pos = np.asarray(data.xipos[entry.root_mj_body_id], dtype=float).copy()
        orn = wxyz_to_xyzw(data.xiquat[entry.root_mj_body_id])
        return pos, orn

    def get_body_base_velocity(self, body_id: int) -> Tuple[np.ndarray, np.ndarray]:
        """Return (linear_vel, angular_vel) of the body base COM in world coordinates."""
        entry = self._require_body(body_id)
        model, data = self._ensure_built()
        if entry.free_dof_adr >= 0:
            lin_vel_origin = np.asarray(
                data.qvel[entry.free_dof_adr:entry.free_dof_adr + 3], dtype=float
            )
            ang_vel_local = np.asarray(
                data.qvel[entry.free_dof_adr + 3:entry.free_dof_adr + 6], dtype=float
            )
            quat_xyzw = wxyz_to_xyzw(
                data.qpos[entry.free_qpos_adr + 3:entry.free_qpos_adr + 7]
            )
            ang_vel_world = quat_rotate_xyzw(quat_xyzw, ang_vel_local)
            com_offset_world = quat_rotate_xyzw(
                quat_xyzw, np.asarray(model.body_ipos[entry.root_mj_body_id], dtype=float)
            )
            lin_vel_com = lin_vel_origin + np.cross(ang_vel_world, com_offset_world)
            return lin_vel_com, ang_vel_world
        return np.zeros(3, dtype=float), np.zeros(3, dtype=float)

    def get_body_mass(self, body_id: int) -> float:
        """Return the base link mass of body_id in kg."""
        entry = self._require_body(body_id)
        model, _ = self._ensure_built()
        if entry.flex_id >= 0:
            return float(sum(
                model.body_mass[bid]
                for bid in set(entry.link_to_mj_body_id.values())
                if bid > 0
            ))
        if entry.root_mj_body_id <= 0:
            return 0.0
        return float(model.body_mass[entry.root_mj_body_id])

    def apply_body_base_wrench_world(
        self,
        body_id: int,
        force_world: Sequence[float],
        torque_world: Sequence[float],
    ) -> None:
        """Apply a world-frame force and torque to the base link COM for one step."""
        entry = self._require_body(body_id)
        _, data = self._ensure_built()
        if entry.root_mj_body_id <= 0:
            return
        data.xfrc_applied[entry.root_mj_body_id, 0:3] += np.asarray(
            force_world, dtype=float
        ).reshape(3)
        data.xfrc_applied[entry.root_mj_body_id, 3:6] += np.asarray(
            torque_world, dtype=float
        ).reshape(3)

    def set_mobile_base_velocity(
        self,
        body_id: int,
        linear_vel: Sequence[float],
        angular_vel: Sequence[float],
    ) -> None:
        """Set world-frame COM linear and angular velocities on a free base."""
        entry = self._require_body(body_id)
        model, data = self._ensure_built()
        if entry.free_dof_adr < 0:
            raise ValueError(f"Body '{entry.name}' has a fixed base.")
        lin_vel_com = np.asarray(linear_vel, dtype=float).reshape(3)
        ang_vel_world = np.asarray(angular_vel, dtype=float).reshape(3)
        quat_xyzw = wxyz_to_xyzw(
            data.qpos[entry.free_qpos_adr + 3:entry.free_qpos_adr + 7]
        )
        com_offset_world = quat_rotate_xyzw(
            quat_xyzw, np.asarray(model.body_ipos[entry.root_mj_body_id], dtype=float)
        )
        data.qvel[entry.free_dof_adr:entry.free_dof_adr + 3] = (
            lin_vel_com - np.cross(ang_vel_world, com_offset_world)
        )
        data.qvel[entry.free_dof_adr + 3:entry.free_dof_adr + 6] = quat_rotate_xyzw(
            quat_conjugate_xyzw(quat_xyzw), ang_vel_world
        )

    def get_mobile_base_pose_and_velocity(
        self, body_id: int
    ) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """Return (pos, orn_xyzw, linear_vel, angular_vel) of the base link."""
        pos, orn = self.get_body_base_pose(body_id)
        lin_vel, ang_vel = self.get_body_base_velocity(body_id)
        return pos, orn, lin_vel, ang_vel

    def set_camera(
        self, pos: Sequence[float], dist: float, pitch: float, yaw: float
    ) -> None:
        """Update the optional passive MuJoCo debug viewer camera."""
        self._viewer.set_camera(pos, dist, pitch, yaw)

    def disconnect(self) -> None:
        """Release viewer and simulation resources."""
        self._viewer.close()
        self._model = None
        self._data = None
