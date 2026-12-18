# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Actuator control modes (position, velocity, torque, admittance) for MuJoCo."""

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import mujoco
import numpy as np
from physics_sim_py.GenericPhysicsSimulation import resolve_motor_params

EFFORT_COMMAND_MODES = ('torque', 'admittance')
MAX_VELOCITY_REF_LEAD = 0.05

# Physical PD defaults for MuJoCo general actuators when motor_params are not
# explicitly configured in the scene YAML.
DEFAULT_REVOLUTE_KP = 400.0
DEFAULT_REVOLUTE_KD = 40.0
DEFAULT_PRISMATIC_KP = 1500.0
DEFAULT_PRISMATIC_KD = 80.0
DEFAULT_REVOLUTE_KV = 40.0
DEFAULT_PRISMATIC_KV = 80.0
DEFAULT_VELOCITY_SERVO_OMEGA = 80.0
DEFAULT_VELOCITY_DAMPING_TAU = 0.018
DEFAULT_VELOCITY_DOB_TAU = 0.05
DEFAULT_VELOCITY_DOB_EFFORT_FRACTION = 0.5
MIN_SERVO_INERTIA = 0.05
DEFAULT_MIN_EFFORT_LIMIT = 20.0
DEFAULT_MAX_VELOCITY_LIMIT = 10.0

# Admittance joint model defaults matching physics_sim_pybullet so shared scene
# configs (e.g. pick_and_sort_scene.yaml) work without modification.
ADMITTANCE_DEFAULTS = {
    'armature': 0.1,
    'max_reference_lead': 0.2,
    'torque_margin': 0.1,
    'position_gain': 0.1,
    'velocity_gain': 1.0,
    'feedback_frequency': 20.0,
}


def admittance_params(options: dict) -> dict:
    """Merge scene admittance overrides into defaults."""
    overrides = options.get('admittance') or {}
    unknown = set(overrides) - set(ADMITTANCE_DEFAULTS)
    if unknown:
        raise ValueError(f'Unknown admittance options: {", ".join(sorted(unknown))}')
    return {**ADMITTANCE_DEFAULTS, **overrides}


def admittance_step(
    q: np.ndarray,
    dq: np.ndarray,
    q_ref: np.ndarray,
    qd_ref: np.ndarray,
    tau: np.ndarray,
    inertia: np.ndarray,
    dt: float,
    lead: float,
    lower: np.ndarray,
    upper: np.ndarray,
    vel_limit: np.ndarray,
    omega: float = 0.0,
) -> Tuple[np.ndarray, np.ndarray]:
    """Advance the joint admittance reference by one physics step."""
    qdd_ref = tau / inertia - (omega ** 2) * (q_ref - q) - 2.0 * omega * (qd_ref - dq)
    qd_next = np.clip(qd_ref + qdd_ref * dt, -vel_limit, vel_limit)
    free = q_ref + qd_next * dt
    bounded = np.clip(np.clip(free, q - lead, q + lead), lower, upper)
    qd_next = np.where(bounded != free, (bounded - q_ref) / dt, qd_next)
    return bounded, qd_next


def admittance_force_limits(
    tau: np.ndarray,
    gravity: np.ndarray,
    effort_limits: np.ndarray,
    margin: float,
) -> np.ndarray:
    """Compute motor torque caps for admittance effort mode."""
    caps = np.abs(tau) + np.abs(gravity) + margin * effort_limits
    return np.minimum(caps, effort_limits)


@dataclass
class JointActuatorSpec:
    """Compiled MuJoCo indices and limits for one actuated joint."""

    name: str
    joint_type: str
    lower: float
    upper: float
    effort_limit: float
    velocity_limit: float
    mj_joint_id: int = -1
    mj_actuator_id: int = -1
    qpos_adr: int = -1
    dof_adr: int = -1


@dataclass
class BodyControlState:
    """Runtime control state for an articulated body."""

    joints: List[JointActuatorSpec]
    options: dict = field(default_factory=dict)
    velocity_refs: Dict[int, float] = field(default_factory=dict)
    velocity_targets: Dict[int, float] = field(default_factory=dict)
    velocity_disturbance: Dict[int, float] = field(default_factory=dict)
    admittance_refs: Dict[int, Tuple[float, float]] = field(default_factory=dict)
    effort_targets: Dict[int, float] = field(default_factory=dict)
    last_command_mode: Dict[int, str] = field(default_factory=dict)
    has_explicit_motor_params: bool = False
    motor_params: List[dict] = field(default_factory=list)

    def clear_refs(
        self, joint_indices: Optional[Sequence[int]] = None
    ) -> None:
        """Clear integrated velocity, effort, and admittance references."""
        if joint_indices is None:
            self.velocity_refs.clear()
            self.velocity_targets.clear()
            self.velocity_disturbance.clear()
            self.admittance_refs.clear()
            self.effort_targets.clear()
            return
        for idx in joint_indices:
            local_idx = int(idx)
            self.velocity_refs.pop(local_idx, None)
            self.velocity_targets.pop(local_idx, None)
            self.velocity_disturbance.pop(local_idx, None)
            self.admittance_refs.pop(local_idx, None)
            self.effort_targets.pop(local_idx, None)


def build_body_control_state(
    joints: List[JointActuatorSpec],
    options: Optional[dict],
) -> BodyControlState:
    """Construct runtime control metadata and resolved motor parameters."""
    opts = dict(options) if options else {}
    has_explicit = bool(opts.get('motor_params'))
    motor_params = resolve_motor_params(
        len(joints),
        joint_groups=opts.get('joint_groups'),
        motor_params_cfg=opts.get('motor_params'),
    )
    return BodyControlState(
        joints=joints,
        options=opts,
        has_explicit_motor_params=has_explicit,
        motor_params=motor_params,
    )


def apply_body_motor_damping(
    model: mujoco.MjModel,
    body_ctrl: BodyControlState,
) -> None:
    """Apply resolved per-joint passive damping when motor_params are set."""
    if not body_ctrl.has_explicit_motor_params:
        return
    for local_idx, spec in enumerate(body_ctrl.joints):
        if spec.dof_adr >= 0:
            model.dof_damping[spec.dof_adr] = float(
                body_ctrl.motor_params[local_idx]['damping']
            )


def reset_body_actuators(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    body_ctrl: BodyControlState,
) -> None:
    """Reset all joint actuators on a body back to their neutral initial state."""
    for local_idx, spec in enumerate(body_ctrl.joints):
        if spec.mj_actuator_id < 0:
            continue
        aid = spec.mj_actuator_id
        eff_lim = _effort_limit(spec, body_ctrl, local_idx)
        model.actuator_gainprm[aid, 0] = 0.0
        model.actuator_biasprm[aid, :] = 0.0
        model.actuator_forcerange[aid, 0] = -eff_lim
        model.actuator_forcerange[aid, 1] = eff_lim
        data.ctrl[aid] = 0.0


def _effort_limit(
    spec: JointActuatorSpec,
    body_ctrl: BodyControlState,
    local_idx: int,
) -> float:
    """Return effective effort limit for a joint."""
    if body_ctrl.has_explicit_motor_params:
        return float(body_ctrl.motor_params[local_idx]['effort_limit'])
    return float(spec.effort_limit)


def _velocity_limit(
    spec: JointActuatorSpec,
    body_ctrl: BodyControlState,
    local_idx: int,
) -> float:
    """Return effective velocity limit for a joint."""
    if body_ctrl.has_explicit_motor_params:
        return float(body_ctrl.motor_params[local_idx]['velocity_limit'])
    return float(spec.velocity_limit)


def _position_gains(
    spec: JointActuatorSpec,
    body_ctrl: BodyControlState,
    local_idx: int,
) -> Tuple[float, float, float]:
    """Return ``(kp, kd, force_limit)`` for position tracking."""
    if body_ctrl.has_explicit_motor_params:
        params = body_ctrl.motor_params[local_idx]
        return float(params['kp']), float(params['kv']), float(params['effort_limit'])
    if spec.joint_type == 'prismatic':
        return DEFAULT_PRISMATIC_KP, DEFAULT_PRISMATIC_KD, float(spec.effort_limit)
    force_cap = max(float(spec.effort_limit) * 5.0, 240.0)
    return DEFAULT_REVOLUTE_KP, DEFAULT_REVOLUTE_KD, force_cap


def _velocity_gain(
    spec: JointActuatorSpec,
    body_ctrl: BodyControlState,
    local_idx: int,
) -> Tuple[float, float]:
    """Return ``(kv, force_limit)`` for velocity tracking."""
    if body_ctrl.has_explicit_motor_params:
        params = body_ctrl.motor_params[local_idx]
        return float(params['kv']), float(params['effort_limit'])
    if spec.joint_type == 'prismatic':
        return DEFAULT_PRISMATIC_KV, float(spec.effort_limit)
    force_cap = max(float(spec.effort_limit) * 5.0, 240.0)
    return DEFAULT_REVOLUTE_KV, force_cap


def _configure_position_actuator(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    act_id: int,
    kp: float,
    kd: float,
    force_limit: float,
    q_target: float,
    qd_target: float = 0.0,
    feedforward: float = 0.0,
) -> None:
    """Configure a MuJoCo general actuator as an implicit PD position tracker."""
    model.actuator_gainprm[act_id, 0] = kp
    model.actuator_biasprm[act_id, 0] = feedforward
    model.actuator_biasprm[act_id, 1] = -kp
    model.actuator_biasprm[act_id, 2] = -kd
    model.actuator_forcerange[act_id, 0] = -force_limit
    model.actuator_forcerange[act_id, 1] = force_limit
    # General actuator force: gainprm[0]*ctrl + biasprm[0] + biasprm[1]*q + biasprm[2]*qd.
    ctrl = q_target + (kd / kp) * qd_target if kp > 0.0 else 0.0
    data.ctrl[act_id] = ctrl


def _configure_velocity_actuator(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    act_id: int,
    kv: float,
    force_limit: float,
    qd_target: float,
    feedforward: float = 0.0,
) -> None:
    """Configure a MuJoCo general actuator as an implicit velocity tracker."""
    model.actuator_gainprm[act_id, 0] = kv
    model.actuator_biasprm[act_id, 0] = feedforward
    model.actuator_biasprm[act_id, 1] = 0.0
    model.actuator_biasprm[act_id, 2] = -kv
    model.actuator_forcerange[act_id, 0] = -force_limit
    model.actuator_forcerange[act_id, 1] = force_limit
    data.ctrl[act_id] = qd_target


def _configure_torque_actuator(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    act_id: int,
    force_limit: float,
    torque: float,
) -> None:
    """Configure a MuJoCo general actuator for direct torque/force output."""
    model.actuator_gainprm[act_id, 0] = 1.0
    model.actuator_biasprm[act_id, 0] = 0.0
    model.actuator_biasprm[act_id, 1] = 0.0
    model.actuator_biasprm[act_id, 2] = 0.0
    model.actuator_forcerange[act_id, 0] = -force_limit
    model.actuator_forcerange[act_id, 1] = force_limit
    data.ctrl[act_id] = float(np.clip(torque, -force_limit, force_limit))


def _gravity_torques(model: mujoco.MjModel, data: mujoco.MjData) -> np.ndarray:
    """Return generalized bias forces (gravity + Coriolis) at current state."""
    return np.asarray(data.qfrc_bias, dtype=float)


def _dof_diagonal_inertia(model: mujoco.MjModel, data: mujoco.MjData, dof_adr: int) -> float:
    """Return the diagonal mass-matrix entry ``M[dof_adr, dof_adr]`` in O(1)."""
    diag_idx = int(model.M_rowadr[dof_adr] + model.M_rownnz[dof_adr] - 1)
    return max(float(data.M[diag_idx]), 1e-6)


def _diagonal_mass_inertia(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    dof_indices: Sequence[int],
) -> np.ndarray:
    """Return diagonal joint-space mass-matrix entries for ``dof_indices``."""
    return np.array(
        [_dof_diagonal_inertia(model, data, d) for d in dof_indices],
        dtype=float,
    )


def _clip_velocity_for_limits(
    spec: JointActuatorSpec,
    q_curr: float,
    vel_cmd: float,
    vel_limit: Optional[float] = None,
) -> float:
    """Clip velocity to velocity limits and a 1-second soft joint-limit barrier."""
    limit = spec.velocity_limit if vel_limit is None else float(vel_limit)
    vel_clipped = float(np.clip(vel_cmd, -limit, limit))
    if np.isfinite(spec.lower) and np.isfinite(spec.upper) and spec.lower < spec.upper:
        vel_clipped = float(
            np.clip(vel_clipped, spec.lower - q_curr, spec.upper - q_curr)
        )
    return vel_clipped


def _apply_velocity_actuator_for_joint(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    body_ctrl: BodyControlState,
    local_idx: int,
    vel_clipped: float,
    timestep: float,
    advance_ref: bool,
) -> None:
    """Configure one joint's velocity actuator, optionally stepping internal state."""
    spec = body_ctrl.joints[local_idx]
    vel_mode = body_ctrl.options.get('velocity_command_mode', 'damping')
    q_curr = float(data.qpos[spec.qpos_adr])
    vel_effective = _clip_velocity_for_limits(
        spec, q_curr, vel_clipped, _velocity_limit(spec, body_ctrl, local_idx)
    )
    ff = float(data.qfrc_bias[spec.dof_adr]) if spec.joint_type != 'prismatic' else 0.0
    if vel_mode == 'damping':
        if body_ctrl.has_explicit_motor_params or spec.joint_type == 'prismatic':
            kv, force_cap = _velocity_gain(spec, body_ctrl, local_idx)
        else:
            m_diag = _dof_diagonal_inertia(model, data, spec.dof_adr)
            mi = max(m_diag, MIN_SERVO_INERTIA)
            kv = mi / DEFAULT_VELOCITY_DAMPING_TAU
            force_cap = max(float(spec.effort_limit) * 5.0, 240.0)
            if advance_ref and timestep > 0.0:
                tau_dist = float(
                    data.qfrc_smooth[spec.dof_adr]
                    - data.qfrc_actuator[spec.dof_adr]
                    + data.qfrc_bias[spec.dof_adr]
                    + data.qfrc_constraint[spec.dof_adr]
                )
                alpha = min(1.0, timestep / DEFAULT_VELOCITY_DOB_TAU)
                dob_cap = float(spec.effort_limit) * DEFAULT_VELOCITY_DOB_EFFORT_FRACTION
                dob_prev = body_ctrl.velocity_disturbance.get(local_idx, 0.0)
                dob_next = float(
                    np.clip(
                        (1.0 - alpha) * dob_prev + alpha * (-tau_dist),
                        -dob_cap,
                        dob_cap,
                    )
                )
                body_ctrl.velocity_disturbance[local_idx] = dob_next
            ff += body_ctrl.velocity_disturbance.get(local_idx, 0.0)
        _configure_velocity_actuator(
            model, data, spec.mj_actuator_id, kv, force_cap, vel_effective, ff
        )
        return

    ref = body_ctrl.velocity_refs.get(local_idx, q_curr)
    if advance_ref:
        ref += vel_effective * timestep
    ref = float(
        np.clip(ref, q_curr - MAX_VELOCITY_REF_LEAD, q_curr + MAX_VELOCITY_REF_LEAD)
    )
    if np.isfinite(spec.lower) and np.isfinite(spec.upper) and spec.lower < spec.upper:
        ref = float(np.clip(ref, spec.lower, spec.upper))
    body_ctrl.velocity_refs[local_idx] = ref
    if body_ctrl.has_explicit_motor_params or spec.joint_type == 'prismatic':
        kp, kd, force_cap = _position_gains(spec, body_ctrl, local_idx)
    else:
        mi = max(_dof_diagonal_inertia(model, data, spec.dof_adr), MIN_SERVO_INERTIA)
        kp = (DEFAULT_VELOCITY_SERVO_OMEGA ** 2) * mi
        kd = 2.0 * DEFAULT_VELOCITY_SERVO_OMEGA * mi
        force_cap = max(float(spec.effort_limit) * 5.0, 240.0)
    _configure_position_actuator(
        model, data, spec.mj_actuator_id, kp, kd, force_cap, ref, vel_effective, ff
    )


def _apply_effort_actuators(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    body_ctrl: BodyControlState,
    pairs: Sequence[Tuple[int, float]],
    timestep: float,
    advance_ref: bool,
) -> None:
    """Configure torque or admittance effort actuators for ``pairs``."""
    mode = body_ctrl.options.get('effort_command_mode', 'torque')
    if mode not in EFFORT_COMMAND_MODES:
        raise ValueError(
            f"effort_command_mode '{mode}' not supported. "
            f'Supported modes are: {", ".join(EFFORT_COMMAND_MODES)}'
        )

    gravity_comp = bool(body_ctrl.options.get('effort_gravity_compensation', False))
    bias = _gravity_torques(model, data) if gravity_comp else np.zeros(model.nv, dtype=float)

    if mode == 'torque':
        for local_idx, tau_cmd in pairs:
            spec = body_ctrl.joints[local_idx]
            eff_lim = _effort_limit(spec, body_ctrl, local_idx)
            tau_total = tau_cmd + float(bias[spec.dof_adr])
            _configure_torque_actuator(
                model, data, spec.mj_actuator_id, eff_lim, tau_total
            )
            body_ctrl.last_command_mode[local_idx] = 'joint_eff'
        return

    # mode == 'admittance'
    params = admittance_params(body_ctrl.options)
    local_indices = [idx for idx, _ in pairs]
    specs = [body_ctrl.joints[idx] for idx in local_indices]
    dof_indices = [spec.dof_adr for spec in specs]
    q = np.array([float(data.qpos[spec.qpos_adr]) for spec in specs], dtype=float)
    dq = np.array([float(data.qvel[spec.dof_adr]) for spec in specs], dtype=float)
    tau = np.array([val for _, val in pairs], dtype=float)
    effort_limits = np.array(
        [_effort_limit(spec, body_ctrl, idx) for idx, spec in zip(local_indices, specs)],
        dtype=float,
    )
    vel_limits = np.array(
        [_velocity_limit(spec, body_ctrl, idx) for idx, spec in zip(local_indices, specs)],
        dtype=float,
    )
    lower = np.array(
        [spec.lower if np.isfinite(spec.lower) and spec.lower < spec.upper else -np.inf
         for spec in specs],
        dtype=float,
    )
    upper = np.array(
        [spec.upper if np.isfinite(spec.upper) and spec.lower < spec.upper else np.inf
         for spec in specs],
        dtype=float,
    )
    q_ref = np.array(
        [body_ctrl.admittance_refs.get(idx, (q_i, dq_i))[0]
         for idx, q_i, dq_i in zip(local_indices, q, dq)],
        dtype=float,
    )
    qd_ref = np.array(
        [body_ctrl.admittance_refs.get(idx, (q_i, dq_i))[1]
         for idx, q_i, dq_i in zip(local_indices, q, dq)],
        dtype=float,
    )
    if advance_ref:
        own_inertia = _diagonal_mass_inertia(model, data, dof_indices)
        inertia = own_inertia + float(params['armature'])
        q_ref_next, qd_ref_next = admittance_step(
            q=q,
            dq=dq,
            q_ref=q_ref,
            qd_ref=qd_ref,
            tau=tau,
            inertia=inertia,
            dt=timestep,
            lead=float(params['max_reference_lead']),
            lower=lower,
            upper=upper,
            vel_limit=vel_limits,
            omega=float(params['feedback_frequency']),
        )
    else:
        q_ref_next, qd_ref_next = q_ref, qd_ref

    gravity_subset = np.array([float(bias[d]) for d in dof_indices], dtype=float)
    caps = admittance_force_limits(
        tau, gravity_subset, effort_limits, float(params['torque_margin'])
    )

    for i, local_idx in enumerate(local_indices):
        spec = specs[i]
        body_ctrl.admittance_refs[local_idx] = (float(q_ref_next[i]), float(qd_ref_next[i]))
        kp, kd, _ = _position_gains(spec, body_ctrl, local_idx)
        _configure_position_actuator(
            model,
            data,
            spec.mj_actuator_id,
            kp,
            kd,
            float(caps[i]),
            float(q_ref_next[i]),
            float(qd_ref_next[i]),
            float(gravity_subset[i]),
        )
        body_ctrl.last_command_mode[local_idx] = 'joint_eff'


def advance_step_controllers(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    body_ctrl: BodyControlState,
    timestep: float,
) -> None:
    """Advance per-step internal controller states before stepping MuJoCo."""
    for local_idx, vel_clipped in body_ctrl.velocity_targets.items():
        if body_ctrl.joints[local_idx].mj_actuator_id < 0:
            continue
        _apply_velocity_actuator_for_joint(
            model, data, body_ctrl, local_idx, vel_clipped, timestep, advance_ref=True
        )
    effort_pairs = [
        (local_idx, tau)
        for local_idx, tau in body_ctrl.effort_targets.items()
        if body_ctrl.joints[local_idx].mj_actuator_id >= 0
    ]
    if effort_pairs:
        _apply_effort_actuators(
            model,
            data,
            body_ctrl,
            effort_pairs,
            timestep,
            advance_ref=True,
        )


def apply_joint_command(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    body_ctrl: BodyControlState,
    joint_indices: Sequence[int],
    cmd: Sequence[float],
    cmd_type: str,
    timestep: float,
) -> None:
    """Apply a position, velocity, or effort command to a subset of joints."""
    if cmd_type not in ('joint_pos', 'joint_vel', 'joint_eff'):
        raise ValueError(
            f"Control type '{cmd_type}' not supported. "
            "Supported types are: 'joint_pos', 'joint_vel', 'joint_eff'"
        )

    valid_pairs = [
        (int(local_idx), float(val))
        for local_idx, val in zip(joint_indices, cmd)
        if 0 <= int(local_idx) < len(body_ctrl.joints)
        and body_ctrl.joints[int(local_idx)].mj_actuator_id >= 0
    ]
    if not valid_pairs:
        return

    if cmd_type != 'joint_vel':
        for local_idx, _ in valid_pairs:
            body_ctrl.velocity_refs.pop(local_idx, None)
            body_ctrl.velocity_targets.pop(local_idx, None)
            body_ctrl.velocity_disturbance.pop(local_idx, None)
    if cmd_type != 'joint_eff':
        for local_idx, _ in valid_pairs:
            body_ctrl.admittance_refs.pop(local_idx, None)
            body_ctrl.effort_targets.pop(local_idx, None)

    if cmd_type == 'joint_pos':
        for local_idx, target in valid_pairs:
            spec = body_ctrl.joints[local_idx]
            kp, kd, force_cap = _position_gains(spec, body_ctrl, local_idx)
            ff = float(data.qfrc_bias[spec.dof_adr]) if spec.joint_type != 'prismatic' else 0.0
            _configure_position_actuator(
                model, data, spec.mj_actuator_id, kp, kd, force_cap, target, 0.0, ff
            )
            body_ctrl.last_command_mode[local_idx] = cmd_type
        return

    if cmd_type == 'joint_vel':
        for local_idx, vel_cmd in valid_pairs:
            spec = body_ctrl.joints[local_idx]
            vel_lim = _velocity_limit(spec, body_ctrl, local_idx)
            vel_clipped = float(np.clip(vel_cmd, -vel_lim, vel_lim))
            body_ctrl.velocity_targets[local_idx] = vel_clipped
            _apply_velocity_actuator_for_joint(
                model, data, body_ctrl, local_idx, vel_clipped, timestep, advance_ref=False
            )
            body_ctrl.last_command_mode[local_idx] = cmd_type
        return

    # cmd_type == 'joint_eff'
    _apply_effort_actuators(
        model, data, body_ctrl, valid_pairs, timestep, advance_ref=False
    )
    for local_idx, tau_cmd in valid_pairs:
        body_ctrl.effort_targets[local_idx] = tau_cmd
