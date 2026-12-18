# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import numpy as np


# ── Default motor parameters (shared across all backends) ────────────
# These are the fallback values when no motor_params are specified in
# the scene configuration.  Each backend maps them to its native API.
DEFAULT_MOTOR_PARAMS = {
    "kp": 250.0,            # position gain            [Nm/rad]
    "kv": 25.0,             # velocity / damping gain  [Nm·s/rad]
    "effort_limit": 50.0,   # max torque per joint     [Nm]
    "damping": 5.0,         # passive joint damping    [Nm·s/rad]
    "velocity_limit": 10.0, # max joint velocity       [rad/s]
}


def resolve_motor_params(n_joints, joint_groups=None, motor_params_cfg=None):
    """Resolve per-joint motor parameters from a motor_params config block.

    Args:
        n_joints: Total number of joints for the body.
        joint_groups: ``{group_name: [joint_indices]}`` mapping (may be
            ``None``).
        motor_params_cfg: The ``motor_params`` dict from the scene YAML
            (read from ``options["motor_params"]``).  May be ``None``.

    Returns:
        List of dicts, one per joint index ``[0 .. n_joints-1]``.  Each
        dict has keys ``kp``, ``kv``, ``effort_limit``, ``damping``,
        ``velocity_limit`` with float values.
    """
    if motor_params_cfg is None:
        motor_params_cfg = {}

    # Start every joint with the global defaults, then overlay
    # any top-level overrides from the config.
    base = {k: motor_params_cfg.get(k, v)
            for k, v in DEFAULT_MOTOR_PARAMS.items()}

    per_joint = [dict(base) for _ in range(n_joints)]

    # Apply per-joint-group overrides
    group_overrides = motor_params_cfg.get("group_overrides", {})
    if group_overrides and joint_groups:
        for group_name, indices in joint_groups.items():
            if group_name not in group_overrides:
                continue
            overrides = group_overrides[group_name]
            for idx in indices:
                if 0 <= idx < n_joints:
                    for key in DEFAULT_MOTOR_PARAMS:
                        if key in overrides:
                            per_joint[idx][key] = float(overrides[key])

    return per_joint


class GenericPhysicsSimulation:
    def __init__(self, timestep):
        self.body_states = dict()
        self.body_joint_states = dict()
        self.body_joint_names = dict()
        self.body_joint_mimic_map = dict()
        self.body_ft_sensors = dict()
        self.body_sensor_frames = dict()
        self.timestep = timestep

    @property
    def requires_build(self):
        """Whether the provider must be built before stepping."""
        return False

    @property
    def owns_sim_clock(self):
        """Whether the provider supplies authoritative simulation time."""
        return False

    def get_sim_clock(self):
        """Return an authoritative ROS clock message, if the provider has one."""
        return None

    def get_idle_joint_command(self, body_id, joint_indices, initial_positions):
        """Return a hold command for an idle joint subscriber, if supported."""
        return None

    def get_body_marker_resources(self, body_id):
        """Return ``(visual_mesh, collision_mesh)`` resources for debug markers."""
        return None, None

    def config(self, *args, **kwargs):
        raise NotImplementedError

    def reset(self):
        raise NotImplementedError

    def step(self):
        raise NotImplementedError

    def add_body(self, name, urdf, position=(0, 0, 0), orientation=(0, 0, 0, 1), static=False, agent=False):
        raise NotImplementedError

    def remove_body(self, body_id):
        raise NotImplementedError

    def set_body_joints(self, body_id, joint_indices, values):
        raise NotImplementedError

    def get_body_joints(self, body_id, joint_indices):
        raise NotImplementedError

    def get_body_base_frame(self, body_id):
        raise NotImplementedError

    def set_body_pose(self, body_id, position, orientation):
        """Place a body's base link frame at a world pose, at rest.

        The frame is the one the simulation state publishes for the base link,
        not the base's centre of mass.
        """
        raise NotImplementedError

    def attach_body(self, parent_body_id, parent_link_name, child_body_id, child_link_name,
                    disable_collisions=True, max_force=None):
        """Rigidly attach ``child_body_id`` to a parent link, keeping their current relative pose.

        Empty link names refer to the base link. Raises ValueError on invalid input.
        """
        raise NotImplementedError

    def detach_body(self, child_body_id):
        """Remove the attachment of ``child_body_id``. Returns False if it was not attached."""
        raise NotImplementedError

    def set_body_joints_control_command(self, body_id, joint_indices, cmd, cmd_type):
        raise NotImplementedError

    def update_body_states(self):
        raise NotImplementedError

    def build(self):
        raise NotImplementedError

    def save_state(self):
        raise NotImplementedError

    def load_state(self):
        raise NotImplementedError

    def get_body_visual_transform(self, body_id):
        raise NotImplementedError

    def get_body_collision_transform(self, body_id):
        raise NotImplementedError

    def get_body_link_poses(self, body_id):
        """
        Get poses of all links for a body.
        Returns dict: {link_name: [x, y, z, qx, qy, qz, qw]}
        """
        raise NotImplementedError

    def get_links_info(self, body_id):
        """
        Get information about all links for a body, including pose and mesh info.
        Returns list of dicts:
        [
            {
                'name': str,
                'position': [x, y, z],
                'orientation': [x, y, z, w],
                'scale': [sx, sy, sz],
                'mesh_path': str
            },
            ...
        ]
        """
        raise NotImplementedError

    def get_contacts(self):
        """
        Get all contacts in the simulation.
        Returns list of dicts:
        [
            {
                'position': [x, y, z],
                'normal': [nx, ny, nz],
                'force': [fx, fy, fz],
                'torque': [tx, ty, tz],
                'body_a': str,
                'body_b': str,
                'link_a': str,
                'link_b': str
            },
            ...
        ]
        """
        raise NotImplementedError

    # --- Optional mobile base hooks (backend-dependent) ---
    def get_body_base_pose(self, body_id):
        """Return (pos_world[3], quat_xyzw[4]) for the body base."""
        raise NotImplementedError

    def get_body_base_velocity(self, body_id):
        """Return (lin_vel_world[3], ang_vel_world[3]) for the body base."""
        raise NotImplementedError

    def get_body_mass(self, body_id) -> float:
        """Return total body mass in kg if available."""
        raise NotImplementedError

    def apply_body_base_wrench_world(self, body_id, force_world, torque_world):
        """Apply external wrench (world frame) at the body base/COM."""
        raise NotImplementedError

    # --- Optional external-force hooks (viewer drags) ---
    def get_link_pose(self, body_id, link_name):
        """Return (pos_world[3], quat_xyzw[4]) of a link frame.

        The frame is the one :meth:`get_links_info` reports. An empty link name
        or the base link name refers to the base.
        """
        raise NotImplementedError

    def get_link_subtree_mass(self, body_id, link_name) -> float:
        """Return the mass in kg of a link and every link below it."""
        raise NotImplementedError

    def apply_external_force(self, body_id, link_name, force_world, point_world):
        """Apply a force (world frame, N) at a world point on a link for the next step."""
        raise NotImplementedError

    def set_body_color(self, body_id, rgba):
        """Set the visual colour of a body.

        Args:
            body_id: Body identifier returned by :meth:`add_body`.
            rgba: Tuple/list of 4 floats (r, g, b, a) in [0, 1].
        """
        raise NotImplementedError

    def disconnect(self):
        """Disconnect / shut down the simulation."""
        raise NotImplementedError


class GenericSimulatedFTSensor:
    def __init__(self, name, frame_id):
        self.name = name
        self.frame_id = frame_id
        self.data = np.zeros(6)

    def get_force_torque(self):
        return self.data

    def update(self):
        raise NotImplementedError
