# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""State-preserving snapshots and weld attachments for MuJoCo."""

from typing import Dict, Optional, Tuple

import mujoco
import numpy as np

from .control_mode import BodyControlState
from .math_utils import transform_invert, transform_multiply, wxyz_to_xyzw
from .spec_builder import AttachmentEntry, BodyEntry

ATTACHMENT_POS_TOL = 1e-9
ATTACHMENT_QUAT_DOT_TOL = 1.0 - 1e-12


def snapshot_body_states(
    bodies: Dict[int, BodyEntry],
    model: mujoco.MjModel,
    data: mujoco.MjData,
    body_controls: Optional[Dict[int, BodyControlState]] = None,
) -> Dict[int, dict]:
    """Capture per-body transforms, joints, actuators, and control refs."""
    snapshot: Dict[int, dict] = {}
    for body_id, entry in bodies.items():
        state: dict = {
            'free': None,
            'fixed': None,
            'flex_verts': {},
            'joints': {},
            'actuators': {},
            'control': None,
        }
        if entry.flex_id >= 0:
            state['flex_quat_wxyz'] = (
                entry.flex_quat_wxyz.copy() if entry.flex_quat_wxyz is not None else None
            )
            for vname, mj_bid in entry.link_to_mj_body_id.items():
                if mj_bid <= 0:
                    continue
                jnt_adr = int(model.body_jntadr[mj_bid])
                jnt_num = int(model.body_jntnum[mj_bid])
                if jnt_num > 0 and jnt_adr >= 0:
                    q_items = []
                    for jid in range(jnt_adr, jnt_adr + jnt_num):
                        qadr = int(model.jnt_qposadr[jid])
                        dadr = int(model.jnt_dofadr[jid])
                        q_items.append((float(data.qpos[qadr]), float(data.qvel[dadr])))
                    state['flex_verts'][vname] = ('joints', q_items)
                else:
                    state['flex_verts'][vname] = (
                        'fixed',
                        model.body_pos[mj_bid].copy(),
                        model.body_quat[mj_bid].copy(),
                    )
        elif entry.free_qpos_adr >= 0:
            state['free'] = (
                data.qpos[entry.free_qpos_adr:entry.free_qpos_adr + 7].copy(),
                data.qvel[entry.free_dof_adr:entry.free_dof_adr + 6].copy(),
            )
        elif entry.root_mj_body_id >= 0:
            state['fixed'] = (
                model.body_pos[entry.root_mj_body_id].copy(),
                model.body_quat[entry.root_mj_body_id].copy(),
            )
        for spec in entry.joint_specs:
            if spec.qpos_adr >= 0 and spec.dof_adr >= 0:
                state['joints'][spec.name] = (
                    float(data.qpos[spec.qpos_adr]),
                    float(data.qvel[spec.dof_adr]),
                )
            if spec.mj_actuator_id >= 0:
                aid = spec.mj_actuator_id
                act_adr = int(model.actuator_actadr[aid])
                act_num = int(model.actuator_actnum[aid])
                act_vals = (
                    data.act[act_adr:act_adr + act_num].copy()
                    if act_adr >= 0 and act_num > 0
                    else None
                )
                state['actuators'][spec.name] = {
                    'gainprm': model.actuator_gainprm[aid].copy(),
                    'biasprm': model.actuator_biasprm[aid].copy(),
                    'forcerange': model.actuator_forcerange[aid].copy(),
                    'ctrl': float(data.ctrl[aid]),
                    'act': act_vals,
                }
        if body_controls is not None and body_id in body_controls:
            ctrl = body_controls[body_id]
            state['control'] = {
                'velocity_refs': dict(ctrl.velocity_refs),
                'velocity_targets': dict(ctrl.velocity_targets),
                'velocity_disturbance': dict(ctrl.velocity_disturbance),
                'admittance_refs': {
                    k: (float(v[0]), float(v[1]))
                    for k, v in ctrl.admittance_refs.items()
                },
                'effort_targets': dict(ctrl.effort_targets),
                'last_command_mode': dict(ctrl.last_command_mode),
            }
        snapshot[body_id] = state
    return snapshot


def restore_body_states(
    bodies: Dict[int, BodyEntry],
    model: mujoco.MjModel,
    data: mujoco.MjData,
    snapshot: Dict[int, dict],
    body_controls: Optional[Dict[int, BodyControlState]] = None,
) -> None:
    """Restore captured per-body states by stable body ID and joint name."""
    for body_id, state in snapshot.items():
        entry = bodies.get(body_id)
        if entry is None:
            continue
        if entry.flex_id >= 0 and state.get('flex_verts'):
            if state.get('flex_quat_wxyz') is not None:
                entry.flex_quat_wxyz = state['flex_quat_wxyz'].copy()
            flex_verts = state['flex_verts']
            for vname, mj_bid in entry.link_to_mj_body_id.items():
                vstate = flex_verts.get(vname)
                if vstate is None:
                    continue
                if vstate[0] == 'joints':
                    jnt_adr = int(model.body_jntadr[mj_bid])
                    jnt_num = int(model.body_jntnum[mj_bid])
                    q_items = vstate[1]
                    if jnt_adr >= 0 and jnt_num == len(q_items):
                        for offset, (qval, vval) in enumerate(q_items):
                            jid = jnt_adr + offset
                            data.qpos[int(model.jnt_qposadr[jid])] = qval
                            data.qvel[int(model.jnt_dofadr[jid])] = vval
                elif vstate[0] == 'fixed' and mj_bid > 0:
                    model.body_pos[mj_bid] = vstate[1]
                    model.body_quat[mj_bid] = vstate[2]
        elif state['free'] is not None and entry.free_qpos_adr >= 0:
            qpos_free, qvel_free = state['free']
            data.qpos[entry.free_qpos_adr:entry.free_qpos_adr + 7] = qpos_free
            data.qvel[entry.free_dof_adr:entry.free_dof_adr + 6] = qvel_free
        elif state.get('fixed') is not None and entry.root_mj_body_id >= 0:
            fixed_pos, fixed_quat = state['fixed']
            model.body_pos[entry.root_mj_body_id] = fixed_pos
            model.body_quat[entry.root_mj_body_id] = fixed_quat
        actuators = state.get('actuators') or {}
        for spec in entry.joint_specs:
            j_state = state['joints'].get(spec.name)
            if j_state is not None and spec.qpos_adr >= 0 and spec.dof_adr >= 0:
                data.qpos[spec.qpos_adr] = j_state[0]
                data.qvel[spec.dof_adr] = j_state[1]
            act_state = actuators.get(spec.name)
            if act_state is not None and spec.mj_actuator_id >= 0:
                aid = spec.mj_actuator_id
                model.actuator_gainprm[aid] = act_state['gainprm']
                model.actuator_biasprm[aid] = act_state['biasprm']
                model.actuator_forcerange[aid] = act_state['forcerange']
                data.ctrl[aid] = act_state['ctrl']
                act_vals = act_state.get('act')
                act_adr = int(model.actuator_actadr[aid])
                act_num = int(model.actuator_actnum[aid])
                if act_vals is not None and act_adr >= 0 and act_num == len(act_vals):
                    data.act[act_adr:act_adr + act_num] = act_vals
        if body_controls is not None and body_id in body_controls:
            ctrl = body_controls[body_id]
            ctrl.clear_refs()
            ctrl.last_command_mode.clear()
            ctrl_state = state.get('control')
            if ctrl_state is not None:
                ctrl.velocity_refs.update(ctrl_state['velocity_refs'])
                ctrl.velocity_targets.update(ctrl_state['velocity_targets'])
                ctrl.velocity_disturbance.update(ctrl_state['velocity_disturbance'])
                ctrl.admittance_refs.update(
                    {
                        k: (float(v[0]), float(v[1]))
                        for k, v in ctrl_state['admittance_refs'].items()
                    }
                )
                ctrl.effort_targets.update(ctrl_state['effort_targets'])
                ctrl.last_command_mode.update(ctrl_state['last_command_mode'])
    mujoco.mj_forward(model, data)


def attachments_equal(
    first: Dict[int, AttachmentEntry],
    second: Dict[int, AttachmentEntry],
) -> bool:
    """Return True iff two attachment maps have identical weld definitions."""
    if first.keys() != second.keys():
        return False
    for child_id, att_a in first.items():
        att_b = second[child_id]
        if (
            att_a.parent_body_id != att_b.parent_body_id
            or att_a.parent_link_name != att_b.parent_link_name
            or att_a.child_link_name != att_b.child_link_name
            or att_a.disable_collisions != att_b.disable_collisions
        ):
            return False
        if not np.allclose(
            att_a.rel_pos, att_b.rel_pos, atol=ATTACHMENT_POS_TOL, rtol=0.0
        ):
            return False
        quat_dot = abs(float(np.dot(att_a.rel_quat_xyzw, att_b.rel_quat_xyzw)))
        if quat_dot < ATTACHMENT_QUAT_DOT_TOL:
            return False
    return True


def compute_relative_attachment(
    parent_entry: BodyEntry,
    parent_link_name: str,
    child_entry: BodyEntry,
    child_link_name: str,
    data: mujoco.MjData,
) -> Tuple[str, str, np.ndarray, np.ndarray]:
    """Compute child link pose expressed in the parent link frame."""
    resolved_parent = parent_link_name or parent_entry.parsed.base_link
    resolved_child = child_link_name or child_entry.parsed.base_link

    parent_mj_id = parent_entry.link_to_mj_body_id.get(resolved_parent)
    if parent_mj_id is None:
        raise ValueError(
            f"Link '{resolved_parent}' not found in body '{parent_entry.name}'."
        )
    child_mj_id = child_entry.link_to_mj_body_id.get(resolved_child)
    if child_mj_id is None:
        raise ValueError(
            f"Link '{resolved_child}' not found in body '{child_entry.name}'."
        )

    parent_pos = np.asarray(data.xpos[parent_mj_id], dtype=float)
    parent_quat_xyzw = wxyz_to_xyzw(data.xquat[parent_mj_id])
    child_pos = np.asarray(data.xpos[child_mj_id], dtype=float)
    child_quat_xyzw = wxyz_to_xyzw(data.xquat[child_mj_id])

    inv_p_pos, inv_p_quat = transform_invert(parent_pos, parent_quat_xyzw)
    rel_pos, rel_quat = transform_multiply(
        inv_p_pos, inv_p_quat, child_pos, child_quat_xyzw
    )
    return resolved_parent, resolved_child, rel_pos, rel_quat


def make_attachment_entry(
    parent_entry: BodyEntry,
    parent_link_name: str,
    child_entry: BodyEntry,
    child_link_name: str,
    data: mujoco.MjData,
    disable_collisions: bool = True,
) -> AttachmentEntry:
    """Create an AttachmentEntry capturing the current relative pose."""
    resolved_parent, resolved_child, rel_pos, rel_quat_xyzw = (
        compute_relative_attachment(
            parent_entry, parent_link_name, child_entry, child_link_name, data
        )
    )
    return AttachmentEntry(
        child_body_id=child_entry.body_id,
        parent_body_id=parent_entry.body_id,
        parent_link_name=resolved_parent,
        child_link_name=resolved_child,
        rel_pos=rel_pos,
        rel_quat_xyzw=rel_quat_xyzw,
        disable_collisions=bool(disable_collisions),
    )
