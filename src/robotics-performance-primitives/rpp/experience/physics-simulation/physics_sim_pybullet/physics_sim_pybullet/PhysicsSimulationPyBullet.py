# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import json
import hashlib
import tempfile
import os
import xml.etree.ElementTree as ET

import numpy as np
import pybullet as p
import pybullet_data
from . import pybullet_utils as pbu
from physics_sim_py.urdf_utils import parse_visual_info
from physics_sim_py.GenericPhysicsSimulation import GenericPhysicsSimulation
from physics_sim_py.GenericPhysicsSimulation import GenericSimulatedFTSensor
from physics_sim_py.GenericPhysicsSimulation import resolve_motor_params


def _position_control_force_limits(urdf_forces, joint_types):
    """Choose PyBullet position-control force caps by joint dynamics.

    Revolute arm joints need extra force headroom to overcome gravity, while
    prismatic joints such as grippers should retain their physical URDF force
    limit to avoid contact-driven oscillation.
    """
    urdf_forces = np.asarray(urdf_forces, dtype=float)
    joint_types = np.asarray(joint_types, dtype=int)
    revolute = joint_types == p.JOINT_REVOLUTE
    return np.where(revolute, np.maximum(urdf_forces * 5.0, 240.0), urdf_forces)


EFFORT_COMMAND_MODES = ("torque", "admittance")

# Admittance joint model defaults, tuned offline on the FR3 with the stock
# joint impedance gains and 5.5 ms of state latency at 240 Hz.
ADMITTANCE_DEFAULTS = {
    # Reflected rotor inertia added to each joint's own inertia [kg m^2].
    "armature": 0.1,
    # Bound on how far the reference may lead the joint [rad].
    "max_reference_lead": 0.2,
    # Motor torque headroom above |command| + |gravity|, as a fraction of
    # the effort limit.
    "torque_margin": 0.1,
    # PyBullet POSITION_CONTROL mixing gains (dimensionless).
    "position_gain": 0.1,
    "velocity_gain": 1.0,
    # Natural frequency of the force feedback that pulls the reference back
    # to the measured joint, critically damped [rad/s]. A blocked joint leads
    # by tau / (w^2 inertia), so the lead, and the motor's push, go when the
    # torque does. Higher values cut the delay margin of the impedance loop.
    # 0 disables it.
    "feedback_frequency": 20.0,
}


def _admittance_params(options):
    """Merge scene ``admittance`` overrides into the defaults."""
    overrides = options.get("admittance") or {}
    unknown = set(overrides) - set(ADMITTANCE_DEFAULTS)
    if unknown:
        raise ValueError("Unknown admittance options: %s" % ", ".join(sorted(unknown)))
    return {**ADMITTANCE_DEFAULTS, **overrides}


def _admittance_step(q, dq, q_ref, qd_ref, tau, inertia, dt, lead, lower, upper, vel_limit,
                     omega=0.0):
    """Advance the joint admittance reference by one physics step.

    Integrates ``inertia * qdd_ref = tau - k * (q_ref - q) - c * (qd_ref - dq)``
    with semi-implicit Euler, where ``k = omega**2 * inertia`` and
    ``c = 2 * omega * inertia`` pull the reference back to the measured joint
    with critical damping. In free motion the motor keeps the reference on
    the joint, so only ``tau`` acts. The reference stays within ``lead`` of
    the measured position and inside the joint limits. A clipped reference
    keeps only the velocity it really moved with, so a blocked joint does not
    wind up.

    Returns:
        The new reference position and velocity.
    """
    qdd_ref = tau / inertia - omega ** 2 * (q_ref - q) - 2.0 * omega * (qd_ref - dq)
    qd_ref = np.clip(qd_ref + qdd_ref * dt, -vel_limit, vel_limit)
    free = q_ref + qd_ref * dt
    bounded = np.clip(np.clip(free, q - lead, q + lead), lower, upper)
    qd_ref = np.where(bounded != free, (bounded - q_ref) / dt, qd_ref)
    return bounded, qd_ref


def _admittance_force_limits(tau, gravity, effort_limits, margin):
    """Motor torque caps for the admittance joint model.

    The motor carries gravity and the commanded torque, plus a margin of the
    effort limit. A blocked joint pushes with at most this cap rather than
    the full limit, and the force feedback of ``_admittance_step`` removes
    the push once the commanded torque is gone.
    """
    effort_limits = np.asarray(effort_limits, dtype=float)
    caps = np.abs(tau) + np.abs(gravity) + margin * effort_limits
    return np.minimum(caps, effort_limits)


def _parse_urdf_link_colors(urdf_path):
    """Parse URDF and return a dict mapping link_name -> (r, g, b, a).

    Resolves top-level ``<material>`` definitions (with ``<color rgba=...>``)
    and per-``<visual>`` material references.  Returns only links that have
    an explicit colour; links without a material entry are omitted.
    """
    tree = ET.parse(urdf_path)  # nosec B314: local robot or scene model file, not untrusted input
    root = tree.getroot()

    # 1. Collect top-level material definitions:  <material name="X"><color rgba="..."/></material>
    global_materials = {}
    for mat in root.findall("material"):
        name = mat.get("name")
        color_el = mat.find("color")
        if name and color_el is not None:
            rgba_str = color_el.get("rgba", "")
            parts = rgba_str.split()
            if len(parts) == 4:
                global_materials[name] = tuple(float(x) for x in parts)

    # 2. Walk each <link> → <visual> → <material>
    link_colors = {}
    for link in root.findall(".//link"):
        link_name = link.get("name")
        if not link_name:
            continue
        visual = link.find("visual")
        if visual is None:
            continue
        mat = visual.find("material")
        if mat is None:
            continue
        # Inline colour takes priority
        color_el = mat.find("color")
        if color_el is not None:
            rgba_str = color_el.get("rgba", "")
            parts = rgba_str.split()
            if len(parts) == 4:
                link_colors[link_name] = tuple(float(x) for x in parts)
                continue
        # Otherwise resolve by material name
        mat_name = mat.get("name")
        if mat_name and mat_name in global_materials:
            link_colors[link_name] = global_materials[mat_name]

    return link_colors


def _resolve_mesh_filename(filename, urdf_dir):
    """Resolve a URDF mesh filename to an absolute path.

    Handles ``package://`` URIs (via ament_index), ``file://`` URIs, relative
    paths (joined against *urdf_dir*), and already-absolute paths.
    """
    if filename.startswith("package://"):
        try:
            from ament_index_python.packages import get_package_share_directory
            parts = filename.split("/")
            pkg = parts[2]
            rel = "/".join(parts[3:])
            return os.path.join(get_package_share_directory(pkg), rel)
        except Exception:
            pass  # Fall through to relative-path logic
        # Strip the package:// prefix as last resort
        stripped = filename.split("://", 1)[1]
        return os.path.join(urdf_dir, stripped.split("/", 1)[-1])
    if filename.startswith("file://"):
        return filename[7:]
    if not os.path.isabs(filename):
        return os.path.join(urdf_dir, filename)
    return filename


def _materialize_package_meshes(urdf_path):
    """Create a PyBullet-loadable URDF with package mesh URIs resolved."""
    try:
        tree = ET.parse(urdf_path)  # nosec B314: local robot or scene model file, not untrusted input
    except Exception:
        return urdf_path

    changed = False
    urdf_dir = os.path.dirname(os.path.abspath(urdf_path))
    for link in tree.getroot().findall("link"):
        for visual in list(link.findall("visual")):
            mesh = visual.find("geometry/mesh")
            if mesh is not None and mesh.get("filename", "").lower().endswith((".glb", ".gltf")):
                link.remove(visual)
                changed = True
    for mesh in tree.getroot().iter("mesh"):
        filename = mesh.get("filename", "")
        resolved = _resolve_mesh_filename(filename, urdf_dir)
        if resolved != filename and os.path.exists(resolved):
            mesh.set("filename", resolved)
            changed = True

    if not changed:
        return urdf_path

    materialized = tempfile.NamedTemporaryFile(
        mode="w", suffix=".urdf", prefix="physics_sim_pybullet_", delete=False,
    )
    try:
        tree.write(materialized.name, encoding="unicode", xml_declaration=True)
    finally:
        materialized.close()
    return materialized.name


def _parse_urdf_link_meshes(urdf_path):
    """Return ``{link_name: absolute_mesh_path}`` for the first visual mesh per link."""
    try:
        tree = ET.parse(urdf_path)  # nosec B314: local robot or scene model file, not untrusted input
    except Exception:
        return {}
    urdf_dir = os.path.dirname(os.path.abspath(urdf_path))
    link_meshes = {}
    for link in tree.getroot().findall(".//link"):
        link_name = link.get("name")
        if not link_name:
            continue
        visual = link.find("visual")
        if visual is None:
            continue
        geom = visual.find("geometry")
        if geom is None:
            continue
        mesh_el = geom.find("mesh")
        if mesh_el is None:
            continue
        filename = mesh_el.get("filename", "")
        if not filename:
            continue
        link_meshes[link_name] = _resolve_mesh_filename(filename, urdf_dir)
    return link_meshes


def _parse_all_visual_meshes(urdf_path):
    """Return ordered list of ``(link_name, absolute_mesh_path)`` for every ``<visual>``."""
    try:
        tree = ET.parse(urdf_path)  # nosec B314: local robot or scene model file, not untrusted input
    except Exception:
        return []
    urdf_dir = os.path.dirname(os.path.abspath(urdf_path))
    result = []
    for link in tree.getroot().findall(".//link"):
        link_name = link.get("name")
        if not link_name:
            continue
        for visual in link.findall("visual"):
            geom = visual.find("geometry")
            if geom is None:
                continue
            mesh_el = geom.find("mesh")
            if mesh_el is None:
                continue
            filename = mesh_el.get("filename", "")
            if not filename:
                continue
            result.append((link_name, _resolve_mesh_filename(filename, urdf_dir)))
    return result


def _parse_links_with_inertial(urdf_path):
    """Return the set of link names that have an explicit ``<inertial>`` element.

    PyBullet assigns mass=1 kg and unit inertia to any link *without*
    ``<inertial>``.  This function lets us identify (and fix) those links
    after loading.
    """
    try:
        tree = ET.parse(urdf_path)  # nosec B314: local robot or scene model file, not untrusted input
    except Exception:
        return set()
    result = set()
    for link in tree.getroot().findall(".//link"):
        name = link.get("name")
        if name and link.find("inertial") is not None:
            result.add(name)
    return result


def _fix_fake_inertial_masses(obj_id, urdf_path, physics_client_id):
    """Zero-out the 1 kg mass that PyBullet assigns to links without ``<inertial>``.

    When a URDF ``<link>`` has no ``<inertial>`` element, PyBullet defaults
    to ``mass=1, inertia=diag(1,1,1)``.  For decoration links (bolts,
    self-collision filters, sensor frames, …) this adds several kilograms
    of spurious mass to the kinematic chain, significantly increasing
    gravity torques and making the PD controller unable to reach targets
    that the real robot (and MuJoCo) can achieve.

    This function resets those links to near-zero mass and inertia.
    """
    links_with_inertial = _parse_links_with_inertial(urdf_path)
    n_joints = p.getNumJoints(obj_id, physicsClientId=physics_client_id)
    n_fixed = 0
    for i in range(n_joints):
        link_name = p.getJointInfo(obj_id, i, physicsClientId=physics_client_id)[12].decode()
        if link_name not in links_with_inertial:
            mass = p.getDynamicsInfo(obj_id, i, physicsClientId=physics_client_id)[0]
            if mass == 1.0:
                p.changeDynamics(obj_id, i,
                                 mass=0.001,
                                 localInertiaDiagonal=[1e-9, 1e-9, 1e-9],
                                 physicsClientId=physics_client_id)
                n_fixed += 1
    if n_fixed:
        print(f"[INFO] Fixed {n_fixed} decoration link(s) with fake 1 kg mass → 0.001 kg")


def _read_mtl_material(obj_path):
    """Read an OBJ's MTL and return ``(kd_rgba_or_none, texture_path_or_none)``.

    Parses the ``mtllib`` directive in the OBJ, reads the first material's
    ``Kd`` (diffuse colour) and ``map_Kd`` (diffuse texture).
    """
    import re as _re
    if not obj_path or not os.path.isfile(obj_path):
        return None, None
    obj_dir = os.path.dirname(obj_path)
    try:
        mtl_name = None
        with open(obj_path, "r") as f:
            for line in f:
                if line.startswith("mtllib "):
                    mtl_name = line.split(None, 1)[1].strip()
                    break
                if line.startswith("v "):
                    break  # past header
        if not mtl_name:
            return None, None
        mtl_path = os.path.join(obj_dir, mtl_name)
        if not os.path.isfile(mtl_path):
            return None, None
        with open(mtl_path, "r") as f:
            mtl_text = f.read()
        kd_rgba = None
        kd_match = _re.search(r"^Kd\s+([\d.]+)\s+([\d.]+)\s+([\d.]+)", mtl_text, _re.MULTILINE)
        if kd_match:
            kd_rgba = (float(kd_match.group(1)), float(kd_match.group(2)),
                       float(kd_match.group(3)), 1.0)
        tex_path = None
        tex_match = _re.search(r"^map_Kd\s+(.+)$", mtl_text, _re.MULTILINE)
        if tex_match:
            tex_file = tex_match.group(1).strip()
            candidate = os.path.join(obj_dir, tex_file)
            if os.path.isfile(candidate):
                tex_path = candidate
        # If the MTL has a texture but no explicit Kd, default to neutral
        # white so the texture renders at full brightness instead of black.
        if tex_path and kd_rgba is None:
            kd_rgba = (1.0, 1.0, 1.0, 1.0)
        return kd_rgba, tex_path
    except Exception:
        return None, None


def _apply_obj_materials(obj_id, urdf_path, physics_client_id):
    """Load MTL textures and fix ``Kd`` for OBJ meshes that PyBullet rendered black.

    ``URDF_USE_MATERIAL_COLORS_FROM_MTL`` reads ``Kd`` from MTL files and
    handles multi-material OBJs correctly, but it:

    * Does **not** load ``map_Kd`` (diffuse texture) images.
    * Defaults to black ``(0,0,0,1)`` when the MTL has no ``Kd`` line
      (even if it has ``map_Kd``).

    This helper:

    * Parses every ``<visual>`` in the URDF.
    * For each OBJ mesh that PyBullet rendered black, reads the companion
      MTL for ``Kd`` and ``map_Kd``.
    * Loads textures via ``p.loadTexture()`` and applies per-link.
    * Only re-applies ``Kd`` colour when the link is currently black — it
      must **not** overwrite correct multi-material colours that PyBullet
      already loaded from the MTL.

    Uses link-name → link-index matching so it works even when PyBullet
    auto-generates visual shapes for collision-only links.
    """
    all_visuals = _parse_all_visual_meshes(urdf_path)
    if not all_visuals:
        return

    # Build link_name → link_index mapping
    n_joints = p.getNumJoints(obj_id, physics_client_id)
    name_to_idx = {}
    for ji in range(n_joints):
        info = p.getJointInfo(obj_id, ji, physics_client_id)
        child_name = info[12].decode("utf-8")
        name_to_idx[child_name] = ji  # link index == joint index
    # Base link (index -1)
    try:
        tree = ET.parse(urdf_path)  # nosec B314: local robot or scene model file, not untrusted input
        first_link = tree.getroot().find("link")
        if first_link is not None:
            name_to_idx[first_link.get("name", "base_link")] = -1
    except Exception:
        pass

    # Build a set of link indices currently rendered black
    vis_data = p.getVisualShapeData(obj_id, physicsClientId=physics_client_id)
    black = (0.0, 0.0, 0.0, 1.0)
    black_links = set()
    for v in vis_data:
        if tuple(round(c, 4) for c in v[7]) == black:
            black_links.add(v[1])

    # Count URDF visuals per link to detect multi-visual links
    from collections import Counter
    link_vis_counts = Counter(ln for ln, _ in all_visuals)
    link_tex_applied = set()

    for link_name, mesh_path in all_visuals:
        if not mesh_path.lower().endswith(".obj"):
            continue
        link_idx = name_to_idx.get(link_name)
        if link_idx is None:
            continue

        multi = link_vis_counts[link_name] > 1
        kd_rgba, tex_path = _read_mtl_material(mesh_path)

        kwargs = {"physicsClientId": physics_client_id}

        # Texture: load and apply if present.
        # For multi-visual links, only the first texture found is used.
        if tex_path and link_idx not in link_tex_applied:
            try:
                tex_id = p.loadTexture(tex_path, physicsClientId=physics_client_id)
                if tex_id >= 0:
                    kwargs["textureUniqueId"] = tex_id
                    link_tex_applied.add(link_idx)
            except Exception:
                pass

        # Kd colour: only re-apply when PyBullet currently shows black.
        # For links that already have correct colours from
        # URDF_USE_MATERIAL_COLORS_FROM_MTL (including multi-material OBJs),
        # we must NOT overwrite them — changeVisualShape would replace the
        # per-face-group colours with a single uniform colour.
        if link_idx in black_links and kd_rgba:
            kwargs["rgbaColor"] = kd_rgba

        if len(kwargs) > 1:  # more than just physicsClientId
            p.changeVisualShape(obj_id, link_idx, **kwargs)


def _obj_vertex_color(obj_path, max_lines=200):
    """Read the median vertex colour from an OBJ with per-vertex colours.

    Trimesh exports OBJ with ``v x y z r g b`` (6-component vertices) when
    the mesh has per-vertex colours.  We sample the first *max_lines* vertex
    lines and return the median (r, g, b, 1.0) or ``None`` if the file does
    not use per-vertex colours.
    """
    if not obj_path or not os.path.isfile(obj_path):
        return None
    try:
        colors = []
        with open(obj_path, "r") as f:
            for line in f:
                if not line.startswith("v "):
                    if colors:
                        break  # past the vertex block
                    continue
                parts = line.split()
                if len(parts) >= 7:
                    r, g, b = float(parts[4]), float(parts[5]), float(parts[6])
                    colors.append((r, g, b))
                    if len(colors) >= max_lines:
                        break
        if not colors:
            return None
        # Median colour across sampled vertices
        arr = np.array(colors)
        mr, mg, mb = float(np.median(arr[:, 0])), float(np.median(arr[:, 1])), float(np.median(arr[:, 2]))
        return (mr, mg, mb, 1.0)
    except Exception:
        return None


def _fix_missing_mtl_colors(obj_id, urdf_path, physics_client_id):
    """Re-apply colours for links where PyBullet defaulted to black.

    ``URDF_USE_MATERIAL_COLORS_FROM_MTL`` makes PyBullet prefer MTL-file
    colours, but when an OBJ mesh has no MTL it falls back to ``(0,0,0,1)``
    instead of using the URDF ``<material>`` or per-vertex colours.

    Fallback chain for each black link:

    1. URDF ``<material><color rgba=...>`` (explicit URDF colour).
    2. Per-vertex colours in the OBJ file (trimesh DAE→OBJ conversion
       writes ``v x y z r g b``).
    """
    vis_data = p.getVisualShapeData(obj_id, physicsClientId=physics_client_id)
    black = (0.0, 0.0, 0.0, 1.0)
    has_black = any(
        tuple(round(c, 4) for c in v[7]) == black for v in vis_data
    )
    if not has_black:
        return  # Nothing to fix

    # Build link_index → link_name mapping.
    # link -1 is the base link (root link in the URDF).
    n_joints = p.getNumJoints(obj_id, physics_client_id)
    idx_to_name = {}
    for ji in range(n_joints):
        info = p.getJointInfo(obj_id, ji, physics_client_id)
        idx_to_name[ji] = info[12].decode("utf-8")  # child link name

    # Determine base link name from URDF (first <link> element)
    try:
        tree = ET.parse(urdf_path)  # nosec B314: local robot or scene model file, not untrusted input
        first_link = tree.getroot().find("link")
        if first_link is not None:
            idx_to_name[-1] = first_link.get("name", "base_link")
    except Exception:
        idx_to_name[-1] = "base_link"

    # Fallback 1: URDF <material> colours
    link_colors = _parse_urdf_link_colors(urdf_path)

    # Fallback 2: per-vertex colours from OBJ meshes
    link_meshes = _parse_urdf_link_meshes(urdf_path)

    for v in vis_data:
        link_idx = v[1]
        rgba = tuple(round(c, 4) for c in v[7])
        if rgba != black:
            continue  # This link already has a real colour from MTL
        link_name = idx_to_name.get(link_idx)
        if not link_name:
            continue

        # Try URDF material first
        color = link_colors.get(link_name)

        # Fall back to per-vertex colour from OBJ
        if color is None and link_name in link_meshes:
            mesh_path = link_meshes[link_name]
            if mesh_path.lower().endswith(".obj"):
                color = _obj_vertex_color(mesh_path)

        if color is not None:
            p.changeVisualShape(obj_id, link_idx,
                                rgbaColor=color,
                                physicsClientId=physics_client_id)


class PyBulletFTSensor(GenericSimulatedFTSensor):
    def __init__(self, name, frame_id, body_id, joint_id, sim_id):
        super().__init__(name, frame_id)
        self.body_id = body_id
        self.joint_id = joint_id
        self.sim_id = sim_id
        p.enableJointForceTorqueSensor(body_id, joint_id)

    def update(self):
        self.data = p.getJointState(self.body_id, self.joint_id, self.sim_id)[2]




class PhysicsSimulationPyBullet(GenericPhysicsSimulation):
    def __init__(self, timestep, use_gui, n_substeps):
        super().__init__(timestep)
        self.supported_sensor_types = ["6d_force_torque"]  # Camera sensors handled externally
        self.use_gui = use_gui
        self.sim_id = pbu.init_physics(use_gui=use_gui, timestep=timestep, n_substeps=n_substeps)
        self.pb_bodies = dict()
        self._link_index_cache = {}  # (body_id, link_name) -> link index
        self.pb_joint_indices = dict()
        self.pb_n_joints = dict()
        self.pb_body_options = dict()   # body_id -> options dict
        self.pb_body_visual_info = dict()
        self._materialized_urdfs = dict()
        self.pb_attachments = dict()  # child body_id -> {constraint, parent, filtered_pairs}
        self._velocity_refs = dict()  # body_id -> {joint index: integrated position target}
        self.max_velocity_ref_lead = 0.05  # rad
        self._admittance_refs = dict()  # body_id -> {joint index: (position, velocity)}
        # Register the pybullet_data asset path so built-in URDFs
        # (plane.urdf, cube_small.urdf …) can resolve their mesh files.
        p.setAdditionalSearchPath(pybullet_data.getDataPath())
        p.configureDebugVisualizer(p.COV_ENABLE_GUI, 0)
        p.configureDebugVisualizer(p.COV_ENABLE_SHADOWS, 0)
        p.configureDebugVisualizer(p.COV_ENABLE_SINGLE_STEP_RENDERING, 0)
        p.resetDebugVisualizerCamera(cameraPitch=-35, cameraYaw=50, cameraDistance=1.0,
                                     cameraTargetPosition=[0.13, 0.15, 0.03])

    # TODO: IMPLEMENT
    def config(self, *args, **kwargs):
        raise NotImplementedError

    def reset(self):
        p.resetSimulation(self.sim_id)
        self.pb_attachments.clear()
        self._velocity_refs.clear()
        self._admittance_refs.clear()

    def save_state(self):
        p.saveState(self.sim_id)

    def load_state(self):
        p.restoreState(self.sim_id)
        self._admittance_refs.clear()

    def step(self):
        p.stepSimulation(self.sim_id)

    def set_camera(self, pos, dist, pitch, yaw):
        p.resetDebugVisualizerCamera(cameraTargetPosition=pos,
                                     cameraDistance=dist,
                                     cameraPitch=pitch,
                                     cameraYaw=yaw,
                                     physicsClientId=self.sim_id)

    def add_body(self, name, urdf_path, position=(0, 0, 0), orientation=(0, 0, 0, 1),
                 fix_base=False, agent=False, options=None, sensors=None, original_urdf_path=None):
        """
        Add a body to the simulation.
        
        Args:
            name: Unique name for the body
            urdf_path: Path to URDF file to load (may be preprocessed/floating version)
            position: Initial position [x, y, z]
            orientation: Initial orientation quaternion [x, y, z, w]
            fix_base: If True, body base is fixed
            agent: If True, body is a controlled agent
            options: Custom options dict
            sensors: Sensor configurations
            original_urdf_path: Path to the original URDF (before preprocessing).
                               Used for collision cache lookup to match launch file's cache.
                               If None, urdf_path is used for cache lookup.
        """
        # Use original URDF path for collision cache if provided, otherwise use the loaded path
        cache_urdf_path = original_urdf_path if original_urdf_path else urdf_path

        load_urdf_path = _materialize_package_meshes(urdf_path)
        obj_id = p.loadURDF(load_urdf_path, useFixedBase=fix_base, physicsClientId=self.sim_id,
                            flags=p.URDF_USE_MATERIAL_COLORS_FROM_MTL | p.URDF_USE_SELF_COLLISION)
        if load_urdf_path != urdf_path:
            self._materialized_urdfs[obj_id] = load_urdf_path
        p.resetBasePositionAndOrientation(obj_id, position, orientation, physicsClientId=self.sim_id)

        visual_urdf_path = original_urdf_path if original_urdf_path else urdf_path
        self.pb_body_visual_info[obj_id] = parse_visual_info(visual_urdf_path)

        # When OBJ meshes lack MTL files PyBullet defaults every link to
        # black (0,0,0,1).  Detect this and re-apply the URDF <material>
        # colours so the GUI shows the intended appearance.
        _fix_missing_mtl_colors(obj_id, urdf_path, self.sim_id)

        # Load MTL textures (map_Kd) and re-apply Kd colours for OBJ meshes
        # that DO have MTL files — PyBullet reads Kd but ignores map_Kd.
        _apply_obj_materials(obj_id, urdf_path, self.sim_id)

        # Zero-out fake 1 kg masses that PyBullet assigns to links
        # without <inertial> (decoration bolts, sensor frames, etc.).
        _fix_fake_inertial_masses(obj_id, urdf_path, self.sim_id)

        self.pb_bodies[obj_id] = name
        self.pb_body_options[obj_id] = options if options else {}
        self.pb_n_joints[obj_id] = 0
        if p.getNumJoints(obj_id, self.sim_id) > 0:
            self.pb_joint_indices[obj_id] = pbu.get_actuable_joint_indices(obj_id, self.sim_id)
            self.pb_n_joints[obj_id] = len(self.pb_joint_indices[obj_id])
            self.body_joint_names[obj_id] = pbu.get_joint_names(obj_id, self.pb_joint_indices[obj_id], self.sim_id)
            mimic_urdf_path = original_urdf_path if original_urdf_path else urdf_path
            mimic_info = pbu.parse_mimic_joints_from_urdf(mimic_urdf_path)
            name_to_local_idx = {
                joint_name: joint_idx for joint_idx, joint_name in enumerate(self.body_joint_names[obj_id])
            }
            self.body_joint_mimic_map[obj_id] = {}
            for child_name, info in mimic_info.items():
                child_idx = name_to_local_idx.get(child_name)
                parent_idx = name_to_local_idx.get(info["parent"])
                if child_idx is None or parent_idx is None:
                    continue
                self.body_joint_mimic_map[obj_id][child_idx] = {
                    "parent_idx": parent_idx,
                    "multiplier": info["multiplier"],
                    "offset": info["offset"],
                }
            # Disable joints that are almost always in collision (cached per-URDF)
            try:
                cache_dir = os.path.join(tempfile.gettempdir(), "pybullet_self_collision_cache")
                os.makedirs(cache_dir, exist_ok=True)
                urdf_hash = None
                print(f"[DEBUG] PhysicsSimulationPyBullet: Computing hash for cache URDF: {cache_urdf_path}")
                if original_urdf_path:
                    print(f"[DEBUG] PhysicsSimulationPyBullet: (loaded URDF was: {urdf_path})")
                if os.path.isfile(cache_urdf_path):
                    with open(cache_urdf_path, "rb") as f:
                        content = f.read()
                        urdf_hash = hashlib.sha256(content).hexdigest()[:20]
                    print(f"[DEBUG] PhysicsSimulationPyBullet: File exists, content hash ({len(content)} bytes): {urdf_hash}")
                else:
                    # Fall back to path string hash if file not readable
                    urdf_hash = hashlib.sha256(cache_urdf_path.encode()).hexdigest()[:20]
                    print(f"[DEBUG] PhysicsSimulationPyBullet: File NOT found, using path hash: {urdf_hash}")

                cache_file = os.path.join(cache_dir, f"{urdf_hash}.json")
                print(f"[DEBUG] PhysicsSimulationPyBullet: Looking for collision cache at {cache_file}")

                if os.path.exists(cache_file):
                    with open(cache_file, "r") as cf:
                        pairs = json.load(cf)
                    print(f"[DEBUG] PhysicsSimulationPyBullet: Found cache with {len(pairs)} pairs, applying to body {obj_id}")
                    pbu.apply_disabled_collision_pairs(obj_id, pairs, physicsClientId=self.sim_id)
                    print(f"Loaded cached self-collision pairs ({len(pairs)}) for {urdf_path}")
                    for pair in pairs:
                        # Pairs are now stored as [link_name_a, link_name_b]
                        print(f"  - {pair[0]} <-> {pair[1]}")
                else:
                    print(f"[DEBUG] PhysicsSimulationPyBullet: No cache found, computing collision pairs...")
                    pairs = pbu.disable_always_on_self_collisions(obj_id, physicsClientId=self.sim_id,
                                                                  rate=0.7, iterations=1000, debug=False,
                                                                  urdf_path=urdf_path)
                    with open(cache_file, "w") as cf:
                        json.dump(pairs, cf)
                    print(f"Computed & cached {len(pairs)} self-collision pairs at {cache_file}")
            except Exception as e:
                print(f"[DEBUG] PhysicsSimulationPyBullet: Self-collision caching failed ({e}). Computing without cache.")
                pbu.disable_always_on_self_collisions(obj_id, physicsClientId=self.sim_id,
                                                      rate=0.7, iterations=1000, debug=False,
                                                      urdf_path=urdf_path)
        if sensors is not None:
            print("Adding sensors: ")
            print(json.dumps(sensors, indent=4))

            for sensor in sensors:
                if sensor["type"] not in self.supported_sensor_types:
                    print(f"Sensor type {sensor['type']} not supported. Skipping sensor.")
                    continue

                if sensor["type"] == "6d_force_torque":
                    joint_id = pbu.get_joint_id(obj_id, sensor["joint"], self.sim_id)
                    print(f"Enable FT sensor for joint: {sensor['joint']} - id: {joint_id}")
                    p.enableJointForceTorqueSensor(obj_id, joint_id)
                    if obj_id not in self.body_ft_sensors.keys():
                        self.body_ft_sensors[obj_id] = dict()

                    self.body_ft_sensors[obj_id][sensor['name']] = PyBulletFTSensor(
                        name=sensor['name'],
                        frame_id=sensor['frame_id'],
                        body_id=obj_id,
                        joint_id=joint_id,
                        sim_id=self.sim_id
                    )


        print(pbu.print_body_info(obj_id, self.sim_id))
        if agent:
            print(f"--| Actuable joints: {self.pb_n_joints[obj_id]}")
            for jname, jidx in zip(self.body_joint_names[obj_id], self.pb_joint_indices[obj_id]):
                print(f"----| Joint: {jname}, index: {jidx}")
        return obj_id

    def remove_body(self, body_id):
        for child_id in [child for child, att in self.pb_attachments.items()
                         if child == body_id or att["parent"] == body_id]:
            self.detach_body(child_id)
        p.removeBody(body_id, self.sim_id)
        self._velocity_refs.pop(body_id, None)
        materialized_urdf = self._materialized_urdfs.pop(body_id, None)
        if materialized_urdf:
            try:
                os.unlink(materialized_urdf)
            except FileNotFoundError:
                pass
        del self.pb_bodies[body_id]
        self._link_index_cache = {key: idx for key, idx in self._link_index_cache.items()
                                  if key[0] != body_id}
        # A body without joints has no joint indices or names.
        self.pb_joint_indices.pop(body_id, None)
        self.pb_n_joints.pop(body_id, None)
        self.pb_body_visual_info.pop(body_id, None)
        self.body_joint_names.pop(body_id, None)
        self.body_joint_mimic_map.pop(body_id, None)
        if body_id in self.body_ft_sensors:
            del self.body_ft_sensors[body_id]
        if body_id in self.body_sensor_frames:
            del self.body_sensor_frames[body_id]
        # Invalidate cached links_info for this body
        if hasattr(self, '_links_info_cache') and body_id in self._links_info_cache:
            del self._links_info_cache[body_id]

    def build(self):
        return True

    def _map_joint_indices_to_model(self, body_id, joint_indices):
        """
        Maps joint indices to the PyBullet joint indices. The joint indices passed as input are supposed
        to be sequential and starting from 0 to n_joints-1. This function will map the indices to the PyBullet
        joint indices that are not necessarily sequential because fixed joints or other non-controllble
        joints are not part of the actuable indices. For example, the joint indices in pybullet for a
        ur5e with a robotiq gripper can be [2, 3, 4, 5, 6, 7, 12, 14, 15, 17, 18, 19] while the
        input joint indices are sequential [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11].
        """
        indices = []
        for idx in joint_indices:
            if idx >= len(self.pb_joint_indices[body_id]):
                print(
                    f"Joint index {idx} is out of range for body {body_id} with {len(self.pb_joint_indices[body_id])} joints. ")
                continue
            indices.append(self.pb_joint_indices[body_id][idx])
        return indices

    def set_body_joints(self, body_id, joint_indices, values):
        self._velocity_refs.pop(body_id, None)
        indices = self._map_joint_indices_to_model(body_id, joint_indices)
        pbu.set_joint_angles(body_id, values, self.sim_id, joint_indices=indices)

    def get_body_joints(self, body_id, joint_indices):
        indices = self._map_joint_indices_to_model(body_id, joint_indices)
        return pbu.get_joint_angles(body_id, indices, self.sim_id)

    def get_body_base_frame(self, body_id):
        return p.getBodyInfo(body_id, physicsClientId=self.sim_id)[0].decode("utf-8")

    def set_body_pose(self, body_id, position, orientation):
        if body_id not in self.pb_bodies:
            raise ValueError(f"unknown PyBullet body id {body_id}")
        position = np.asarray(position, dtype=float).reshape(3)
        orientation = np.asarray(orientation, dtype=float).reshape(4)
        if not np.isfinite(position).all() or not np.isfinite(orientation).all():
            raise ValueError("body pose contains non-finite values")
        if np.linalg.norm(orientation) <= 1e-12:
            raise ValueError("body orientation must be non-zero")
        orientation = orientation / np.linalg.norm(orientation)
        # The pose is the base link frame, as get_links_info reports it; PyBullet
        # places a base by its inertial frame.
        local_position, local_orientation = p.getDynamicsInfo(
            body_id, -1, physicsClientId=self.sim_id)[3:5]
        inertial_position, inertial_orientation = p.multiplyTransforms(
            position.tolist(), orientation.tolist(), local_position, local_orientation)
        p.resetBasePositionAndOrientation(
            body_id,
            inertial_position,
            inertial_orientation,
            physicsClientId=self.sim_id,
        )
        p.resetBaseVelocity(
            body_id,
            linearVelocity=[0.0, 0.0, 0.0],
            angularVelocity=[0.0, 0.0, 0.0],
            physicsClientId=self.sim_id,
        )

    def _link_index(self, body_id, link_name):
        if not link_name or link_name == self.get_body_base_frame(body_id):
            return -1
        for idx in range(p.getNumJoints(body_id, physicsClientId=self.sim_id)):
            info = p.getJointInfo(body_id, idx, physicsClientId=self.sim_id)
            if info[12].decode("utf-8") == link_name:
                return idx
        raise ValueError(f"link '{link_name}' not found in body '{self.pb_bodies[body_id]}'")

    def _link_com_pose(self, body_id, link_idx):
        if link_idx == -1:
            return p.getBasePositionAndOrientation(body_id, physicsClientId=self.sim_id)
        state = p.getLinkState(body_id, link_idx, computeForwardKinematics=True,
                               physicsClientId=self.sim_id)
        return state[0], state[1]

    def _link_subtree(self, body_id, link_idx):
        parents = {idx: p.getJointInfo(body_id, idx, physicsClientId=self.sim_id)[16]
                   for idx in range(p.getNumJoints(body_id, physicsClientId=self.sim_id))}
        subtree = {link_idx}
        changed = True
        while changed:
            changed = False
            for idx, parent in parents.items():
                if parent in subtree and idx not in subtree:
                    subtree.add(idx)
                    changed = True
        return subtree

    def attach_body(self, parent_body_id, parent_link_name, child_body_id, child_link_name,
                    disable_collisions=True, max_force=None):
        for body_id in (parent_body_id, child_body_id):
            if body_id not in self.pb_bodies:
                raise ValueError(f"unknown PyBullet body id {body_id}")
        if parent_body_id == child_body_id:
            raise ValueError("cannot attach a body to itself")
        if child_body_id in self.pb_attachments:
            raise ValueError(f"body '{self.pb_bodies[child_body_id]}' is already attached")

        parent_link = self._link_index(parent_body_id, parent_link_name)
        child_link = self._link_index(child_body_id, child_link_name)

        # Joint frame = child COM frame, so the current relative pose is kept.
        parent_pos, parent_quat = self._link_com_pose(parent_body_id, parent_link)
        child_pos, child_quat = self._link_com_pose(child_body_id, child_link)
        inv_pos, inv_quat = p.invertTransform(parent_pos, parent_quat)
        rel_pos, rel_quat = p.multiplyTransforms(inv_pos, inv_quat, child_pos, child_quat)

        constraint = p.createConstraint(
            parentBodyUniqueId=parent_body_id,
            parentLinkIndex=parent_link,
            childBodyUniqueId=child_body_id,
            childLinkIndex=child_link,
            jointType=p.JOINT_FIXED,
            jointAxis=[0, 0, 0],
            parentFramePosition=rel_pos,
            childFramePosition=[0, 0, 0],
            parentFrameOrientation=rel_quat,
            childFrameOrientation=[0, 0, 0, 1],
            physicsClientId=self.sim_id,
        )
        # Default ERP lets heavy payloads swing on the constraint and fight the arm's joint motors.
        p.changeConstraint(constraint, erp=0.9, physicsClientId=self.sim_id)
        if max_force is not None and max_force > 0:
            p.changeConstraint(constraint, maxForce=float(max_force), physicsClientId=self.sim_id)

        filtered_pairs = []
        if disable_collisions:
            child_links = [-1] + list(range(p.getNumJoints(child_body_id, physicsClientId=self.sim_id)))
            for parent_idx in self._link_subtree(parent_body_id, parent_link):
                for child_idx in child_links:
                    p.setCollisionFilterPair(parent_body_id, child_body_id, parent_idx, child_idx,
                                             enableCollision=0, physicsClientId=self.sim_id)
                    filtered_pairs.append((parent_idx, child_idx))

        self.pb_attachments[child_body_id] = {
            "constraint": constraint,
            "parent": parent_body_id,
            "filtered_pairs": filtered_pairs,
        }
        return constraint

    def detach_body(self, child_body_id):
        attachment = self.pb_attachments.pop(child_body_id, None)
        if attachment is None:
            return False
        p.removeConstraint(attachment["constraint"], physicsClientId=self.sim_id)
        for parent_idx, child_idx in attachment["filtered_pairs"]:
            p.setCollisionFilterPair(attachment["parent"], child_body_id, parent_idx, child_idx,
                                     enableCollision=1, physicsClientId=self.sim_id)
        return True

    def _send_integrated_velocity_command(self, body_id, indices, q_dot, forces):
        """Track velocities via an integrated position target: VELOCITY_CONTROL motors lag under payload."""
        refs = self._velocity_refs.setdefault(body_id, {})
        q = pbu.get_joint_angles(body_id, indices, self.sim_id)
        vel_limits = pbu.get_joint_vel_limits(body_id, indices, self.sim_id)
        q_dot = np.clip(np.asarray(q_dot, dtype=float), -np.asarray(vel_limits), np.asarray(vel_limits))
        targets = []
        for idx, q_i, v_i in zip(indices, q, q_dot):
            ref = refs.get(idx, q_i) + v_i * self.timestep
            # Bound the lead so a blocked joint (contact, limit) does not wind up.
            ref = float(np.clip(ref, q_i - self.max_velocity_ref_lead, q_i + self.max_velocity_ref_lead))
            refs[idx] = ref
            targets.append(ref)
        p.setJointMotorControlArray(body_id, indices, controlMode=p.POSITION_CONTROL,
                                    targetPositions=targets, targetVelocities=q_dot.tolist(),
                                    forces=forces, physicsClientId=self.sim_id)

    def _joint_dynamics(self, body_id, indices, with_inertia):
        """Joint state, gravity torque and, optionally, own inertia of ``indices``."""
        all_indices = self.pb_joint_indices[body_id]
        states = p.getJointStates(body_id, all_indices, physicsClientId=self.sim_id)
        positions = [state[0] for state in states]
        zeros = [0.0] * len(positions)
        gravity_all = p.calculateInverseDynamics(body_id, positions, zeros, zeros,
                                                 physicsClientId=self.sim_id)
        rows = [all_indices.index(idx) for idx in indices]
        q = np.array([positions[r] for r in rows])
        dq = np.array([states[r][1] for r in rows])
        gravity = np.array([gravity_all[r] for r in rows])
        inertia = None
        if with_inertia:
            mass = np.array(p.calculateMassMatrix(body_id, positions, physicsClientId=self.sim_id))
            # A floating base adds its six degrees of freedom first.
            offset = mass.shape[0] - len(all_indices)
            inertia = np.diag(mass)[np.array(rows) + offset]
        return q, dq, gravity, inertia

    def _send_effort_command(self, body_id, indices, cmd, opts):
        """Apply joint torques directly or through the admittance joint model."""
        mode = opts.get("effort_command_mode", "torque")
        if mode not in EFFORT_COMMAND_MODES:
            raise ValueError("effort_command_mode '%s' not supported. Supported modes are: %s"
                             % (mode, ", ".join(EFFORT_COMMAND_MODES)))
        joint_info = [p.getJointInfo(body_id, idx, physicsClientId=self.sim_id)
                      for idx in indices]
        # For effort commands, use the physical URDF limits.
        effort_limits = np.array([info[10] for info in joint_info])
        effort_command = np.asarray(cmd, dtype=float).copy()
        compensate = opts.get("effort_gravity_compensation", False)
        admittance = mode == "admittance"
        if compensate or admittance:
            q, dq, gravity, inertia = self._joint_dynamics(body_id, indices, admittance)
            if compensate:
                effort_command += gravity
        effort_command = np.clip(effort_command, -effort_limits, effort_limits)
        if not admittance:
            pbu.send_joint_eff_command(
                body_id, effort_command, indices, physicsClientId=self.sim_id
            )
            return
        self._send_admittance_command(body_id, indices, joint_info, effort_command - gravity,
                                      gravity, inertia, effort_limits, q, dq, opts)

    def _send_admittance_command(self, body_id, indices, joint_info, tau, gravity, inertia,
                                 effort_limits, q, dq, opts):
        """Track the torque response of each joint with a force-limited position motor.

        Explicit torques make light joints such as the FR3 wrist oscillate
        under a joint impedance controller fed by delayed state. Here each
        joint follows a reference that integrates ``tau`` through the joint
        inertia plus a rotor armature. The position motor carries gravity and
        is capped near the commanded torque, so contact forces stay bounded.
        """
        params = _admittance_params(opts)
        refs = self._admittance_refs.setdefault(body_id, {})
        q_ref = np.array([refs.get(idx, (q_i, dq_i))[0]
                          for idx, q_i, dq_i in zip(indices, q, dq)])
        qd_ref = np.array([refs.get(idx, (q_i, dq_i))[1]
                           for idx, q_i, dq_i in zip(indices, q, dq)])
        lower = np.array([info[8] for info in joint_info], dtype=float)
        upper = np.array([info[9] for info in joint_info], dtype=float)
        # PyBullet reports an unlimited joint as lower >= upper.
        unlimited = lower >= upper
        lower = np.where(unlimited, -np.inf, lower)
        upper = np.where(unlimited, np.inf, upper)
        vel_limit = np.array([info[11] for info in joint_info], dtype=float)
        vel_limit = np.where(vel_limit > 0.0, vel_limit, np.inf)
        q_ref, qd_ref = _admittance_step(
            q, dq, q_ref, qd_ref, tau, inertia + params["armature"], self.timestep,
            params["max_reference_lead"], lower, upper, vel_limit,
            params["feedback_frequency"])
        for idx, position, velocity in zip(indices, q_ref, qd_ref):
            refs[idx] = (float(position), float(velocity))
        forces = _admittance_force_limits(tau, gravity, effort_limits, params["torque_margin"])
        n = len(indices)
        p.setJointMotorControlArray(body_id, indices, controlMode=p.POSITION_CONTROL,
                                    targetPositions=q_ref.tolist(),
                                    targetVelocities=qd_ref.tolist(),
                                    forces=forces.tolist(),
                                    positionGains=[params["position_gain"]] * n,
                                    velocityGains=[params["velocity_gain"]] * n,
                                    physicsClientId=self.sim_id)

    def _clear_admittance_refs(self, body_id, indices):
        refs = self._admittance_refs.get(body_id)
        if refs:
            for idx in indices:
                refs.pop(idx, None)

    # --- Mobile base hooks ---
    def get_body_base_pose(self, body_id):
        pos, quat = p.getBasePositionAndOrientation(body_id, physicsClientId=self.sim_id)
        return np.array(pos, dtype=float), np.array(quat, dtype=float)

    def get_body_base_velocity(self, body_id):
        lin, ang = p.getBaseVelocity(body_id, physicsClientId=self.sim_id)
        return np.array(lin, dtype=float), np.array(ang, dtype=float)

    def get_body_mass(self, body_id) -> float:
        # Base link mass in Bullet is linkIndex=-1
        mass = p.getDynamicsInfo(body_id, -1, physicsClientId=self.sim_id)[0]
        return float(mass)

    def apply_body_base_wrench_world(self, body_id, force_world, torque_world):
        force_world = np.asarray(force_world, dtype=float).reshape(3)
        torque_world = np.asarray(torque_world, dtype=float).reshape(3)
        p.applyExternalForce(
            objectUniqueId=body_id,
            linkIndex=-1,
            forceObj=force_world.tolist(),
            posObj=[0.0, 0.0, 0.0],
            flags=p.WORLD_FRAME,
            physicsClientId=self.sim_id,
        )
        p.applyExternalTorque(
            objectUniqueId=body_id,
            linkIndex=-1,
            torqueObj=torque_world.tolist(),
            flags=p.WORLD_FRAME,
            physicsClientId=self.sim_id,
        )

    # --- External forces on links ---
    def _cached_link_index(self, body_id, link_name):
        key = (body_id, link_name)
        if key not in self._link_index_cache:
            self._link_index_cache[key] = self._link_index(body_id, link_name)
        return self._link_index_cache[key]

    def _link_frame_pose(self, body_id, link_idx):
        """World pose of a URDF link frame, the frame that get_links_info reports."""
        if link_idx == -1:
            com_pos, com_orn = p.getBasePositionAndOrientation(body_id,
                                                               physicsClientId=self.sim_id)
            dyn_info = p.getDynamicsInfo(body_id, -1, physicsClientId=self.sim_id)
            inv_pos, inv_orn = p.invertTransform(dyn_info[3], dyn_info[4])
            return p.multiplyTransforms(com_pos, com_orn, inv_pos, inv_orn)
        state = p.getLinkState(body_id, link_idx, computeForwardKinematics=True,
                               physicsClientId=self.sim_id)
        return state[4], state[5]

    def get_link_pose(self, body_id, link_name):
        pos, quat = self._link_frame_pose(body_id, self._cached_link_index(body_id, link_name))
        return np.array(pos, dtype=float), np.array(quat, dtype=float)

    def get_link_subtree_mass(self, body_id, link_name) -> float:
        link_idx = self._cached_link_index(body_id, link_name)
        return float(sum(p.getDynamicsInfo(body_id, idx, physicsClientId=self.sim_id)[0]
                         for idx in self._link_subtree(body_id, link_idx)))

    def apply_external_force(self, body_id, link_name, force_world, point_world):
        p.applyExternalForce(
            objectUniqueId=body_id,
            linkIndex=self._cached_link_index(body_id, link_name),
            forceObj=np.asarray(force_world, dtype=float).reshape(3).tolist(),
            posObj=np.asarray(point_world, dtype=float).reshape(3).tolist(),
            flags=p.WORLD_FRAME,
            physicsClientId=self.sim_id,
        )

    def set_body_joints_control_command(self, body_id, joint_indices, cmd, cmd_type):
        if joint_indices is not None:
            indices = self._map_joint_indices_to_model(body_id, joint_indices)

            if cmd is None or cmd_type != "joint_eff":
                self._clear_admittance_refs(body_id, indices)

            # A None command will stop the robot
            if cmd is None:
                pbu.send_joint_vel_command(body_id, np.zeros(len(indices)), indices, physicsClientId=self.sim_id)
                return

            assert len(cmd) == len(indices)

            # Resolve per-joint motor parameters from scene config.
            opts = self.pb_body_options.get(body_id, {})
            has_explicit_motor_params = opts.get("motor_params") is not None
            per_joint = resolve_motor_params(
                self.pb_n_joints[body_id],
                opts.get("joint_groups"),
                opts.get("motor_params"),
            )

            # ── Force limits for position / velocity commands ────────────
            #
            # MuJoCo's position/velocity actuators intentionally have NO
            # forcerange (see mujoco_utils.py "Position and velocity
            # actuators intentionally have NO forcerange …").  This lets
            # the implicit integrator apply whatever torque the PD gains
            # require, so the arm always converges to the target even
            # under heavy gravity loads.
            #
            # To achieve the same behaviour in PyBullet, revolute arm joints
            # need extra maxForce headroom so the constraint-based PD
            # controller is not torque-limited by gravity. Prismatic joints
            # such as grippers have no equivalent gravity-torque requirement,
            # so they retain their physical URDF force limit.
            #
            # When the user explicitly configures motor_params in the
            # scene YAML the effort_limit they set is respected exactly,
            # giving full control for sim-to-real tuning.
            #
            # For effort (torque) commands the URDF effort limit is always
            # used — that directly represents the physical motor limit.
            # ─────────────────────────────────────────────────────────────
            if has_explicit_motor_params:
                eff_forces = np.array([per_joint[i]["effort_limit"] for i in joint_indices])
            else:
                joint_info = [
                    p.getJointInfo(body_id, idx, physicsClientId=self.sim_id)
                    for idx in indices
                ]
                urdf_forces = np.array([info[10] for info in joint_info])
                joint_types = np.array([info[2] for info in joint_info])
                eff_forces = _position_control_force_limits(
                    urdf_forces,
                    joint_types,
                )

            # ── PyBullet gain-semantics adapter ──────────────────────────
            #
            # The shared DEFAULT_MOTOR_PARAMS (GenericPhysicsSimulation)
            # express kp / kv in *physical* units:
            #   kp  [Nm/rad]    – joint stiffness
            #   kv  [Nm·s/rad]  – joint damping
            #
            # MuJoCo, Genesis (PhysX) and ManiSkill interpret these values
            # directly as PD gains in their actuator models:
            #   MuJoCo   : <general gainprm="kp" biasprm="0 -kp -kv"/>
            #              (see MuJoCo docs – Actuator/general)
            #   Genesis  : set_dofs_kp / set_dofs_kv  (in N or Nm)
            #   ManiSkill: drive.stiffness / drive.damping  (SAPIEN/PhysX)
            #
            # PyBullet is fundamentally different.  Its POSITION_CONTROL
            # mode uses an implicit constraint-based PD loop where
            # positionGain (kp) and velocityGain (kv) are *dimensionless
            # mixing coefficients* that control how aggressively the
            # constraint solver corrects position/velocity errors within
            # one simulation step.  The relevant source code is:
            #
            #   bullet3/src/BulletDynamics/Featherstone/
            #       btMultiBodyJointMotor.cpp  (lines ~70-110)
            #
            # where the desired velocity fed into the constraint is:
            #
            #   v_desired = kp * (q_target - q_current) / dt + kv * (qd_target - qd_current)
            #
            # and the motor force is clamped to [-maxForce, +maxForce].
            # Because the position error is divided by *dt* (a very small
            # number, ~0.004 s), even a modest kp value like 250 produces
            # enormous desired velocities, saturating the force limit and
            # causing violent oscillation.
            #
            # PyBullet's own defaults (kp ≈ 0.25, kv ≈ 1.0) are tuned for
            # this formulation and produce critically-damped behaviour with
            # typical time-steps.  See also:
            #   - PyBullet Quickstart Guide, Section "setJointMotorControl2"
            #     https://docs.google.com/document/d/10sXEhzFRSnvFcl3XxNGhnD4N2SedqwdAvK3dsihxVUA
            #   - bullet3 GitHub examples/pybullet/examples/pdControllerExplicit.py
            #     which demonstrates that appropriate kp/kv are O(0.01–1.0).
            #
            # Therefore we intentionally do NOT forward the physics-scale
            # kp / kv from resolve_motor_params() to PyBullet.  Omitting
            # them lets PyBullet fall back to its stable internal defaults.
            # ─────────────────────────────────────────────────────────────

            if cmd_type == "joint_pos":
                pbu.send_joint_pos_command(body_id, cmd, indices,
                                           physicsClientId=self.sim_id,
                                           forces=eff_forces)
            elif cmd_type == "joint_vel":
                if opts.get("velocity_command_mode") == "integrated_position":
                    self._send_integrated_velocity_command(body_id, indices, cmd, eff_forces)
                else:
                    pbu.send_joint_vel_command(body_id, cmd, indices,
                                               physicsClientId=self.sim_id,
                                               forces=eff_forces)
            elif cmd_type == "joint_eff":
                self._send_effort_command(body_id, indices, cmd, opts)
            else:
                raise ValueError(
                    "Control type '%s' not supported. Supported types are: 'joint_pos', 'joint_vel', 'joint_eff'"
                    % cmd_type)

    def get_contacts(self):
        contacts = []
        pb_contacts = p.getContactPoints(physicsClientId=self.sim_id)
        if pb_contacts is None:
            return []

        for pt in pb_contacts:
            body_a_id = pt[1]
            body_b_id = pt[2]
            link_a_id = pt[3]
            link_b_id = pt[4]
            
            body_a_name = self.pb_bodies.get(body_a_id, str(body_a_id))
            body_b_name = self.pb_bodies.get(body_b_id, str(body_b_id))

            # Resolve link names
            if link_a_id == -1:
                link_a_name = p.getBodyInfo(body_a_id, physicsClientId=self.sim_id)[0].decode("utf-8")
            else:
                link_a_name = p.getJointInfo(body_a_id, link_a_id, physicsClientId=self.sim_id)[12].decode("utf-8")

            if link_b_id == -1:
                link_b_name = p.getBodyInfo(body_b_id, physicsClientId=self.sim_id)[0].decode("utf-8")
            else:
                link_b_name = p.getJointInfo(body_b_id, link_b_id, physicsClientId=self.sim_id)[12].decode("utf-8")
            
            position = pt[6] # positionOnB
            normal = pt[7] # contactNormalOnB
            normal_force = pt[9]
            
            force = [normal[0] * normal_force, normal[1] * normal_force, normal[2] * normal_force]
            
            contacts.append({
                'position': position,
                'normal': normal,
                'force': force,
                'torque': [0.0, 0.0, 0.0],
                'body_a': body_a_name,
                'body_b': body_b_name,
                'link_a': link_a_name,
                'link_b': link_b_name,
                'frame_id': 'world'
            })
        return contacts

    def get_body_marker_resources(self, body_id):
        """Return visual and collision mesh resources for debug markers."""
        visual_data = p.getVisualShapeData(body_id, physicsClientId=self.sim_id)
        collision_data = p.getCollisionShapeData(body_id, -1, physicsClientId=self.sim_id)
        visual_mesh = visual_data[0][4] if visual_data else None
        collision_mesh = collision_data[0][4] if collision_data else None
        invalid = {None, b"", b"unknown_file", "", "unknown_file"}
        return (
            None if visual_mesh in invalid else visual_mesh,
            None if collision_mesh in invalid else collision_mesh,
        )

    def _update_body_state(self, body_id):
        """Update and return the state of all links in a body.
        
        Returns a list where:
        - state[0] = base link pose (link -1 in PyBullet terms)
        - state[1..n] = child link poses (link 0..n-1 in PyBullet terms)
        
        This ensures state[0] is always the base link, which is used for TF publishing.
        """
        n_joints = self.pb_n_joints[body_id]
        
        # Always get the base link pose first
        pos, rot = p.getBasePositionAndOrientation(body_id, self.sim_id)
        base_state = np.concatenate((pos, rot))
        
        if n_joints > 0:
            # state[0] = base, state[1..n] = links 0..n-1
            state = [base_state] + [None] * n_joints
            for i in range(n_joints):
                pb_state = p.getLinkState(body_id, i, physicsClientId=self.sim_id)
                state[i + 1] = np.concatenate((pb_state[0], pb_state[1]))
            return state

        return [base_state]

    def _update_body_joint_state(self, body_id):
        n_joints = self.pb_n_joints[body_id]
        if n_joints > 0:
            jstate = dict()
            jstate["names"] = self.body_joint_names[body_id]
            jstate["pos"] = [0] * n_joints
            jstate["vel"] = [0] * n_joints
            jstate["eff"] = [0] * n_joints
            states = p.getJointStates(body_id, self.pb_joint_indices[body_id], self.sim_id)
            for i in range(n_joints):
                jstate["pos"][i] = states[i][0]
                jstate["vel"][i] = states[i][1]
                jstate["eff"][i] = states[i][3]
            return jstate
        return None

    def update_body_states(self):
        for (body_id, name) in self.pb_bodies.items():
            self.body_states[body_id] = self._update_body_state(body_id)
            self.body_joint_states[body_id] = self._update_body_joint_state(body_id)
            if body_id in self.body_ft_sensors.keys():
                for sensor in self.body_ft_sensors[body_id].values():
                    sensor.update()

    def get_body_visual_transform(self, body_id):
        visual_mesh = p.getVisualShapeData(body_id, physicsClientId=self.sim_id)
        if len(visual_mesh) > 0:
            pos, rot = visual_mesh[0][5], visual_mesh[0][6]
            return np.concatenate((np.array(pos), np.array(rot)))
        else:
            return np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0])

    def get_body_collision_transform(self, body_id):
        collision_mesh = p.getCollisionShapeData(body_id, physicsClientId=self.sim_id)
        if len(collision_mesh) > 0:
            pos, rot = collision_mesh[0][5], collision_mesh[0][6]
            return np.concatenate((np.array(pos), np.array(rot)))
        else:
            return np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0])

    def get_body_link_poses(self, body_id):
        poses = {}
        # Base link
        com_pos, com_orn = p.getBasePositionAndOrientation(body_id, self.sim_id)
        
        # Get local inertial frame (CoM relative to Link Frame)
        dyn_info = p.getDynamicsInfo(body_id, -1, physicsClientId=self.sim_id)
        local_inertial_pos = dyn_info[3]
        local_inertial_orn = dyn_info[4]
        
        # T_world_link = T_world_com * T_link_com^-1
        inv_local_pos, inv_local_orn = p.invertTransform(local_inertial_pos, local_inertial_orn)
        pos, rot = p.multiplyTransforms(com_pos, com_orn, inv_local_pos, inv_local_orn)

        # Get base link name
        base_name = p.getBodyInfo(body_id, physicsClientId=self.sim_id)[0].decode("utf-8")
        poses[base_name] = [pos[0], pos[1], pos[2], rot[0], rot[1], rot[2], rot[3]]

        num_joints = p.getNumJoints(body_id, self.sim_id)
        for i in range(num_joints):
            joint_info = p.getJointInfo(body_id, i, self.sim_id)
            link_name = joint_info[12].decode("utf-8")
            # Use indices 4 and 5 for worldLinkFramePosition and worldLinkFrameOrientation
            link_state = p.getLinkState(body_id, i, physicsClientId=self.sim_id)
            pos = link_state[4] 
            rot = link_state[5]
            poses[link_name] = [pos[0], pos[1], pos[2], rot[0], rot[1], rot[2], rot[3]]
            
        return poses

    def get_links_info(self, body_id):
        """Return per-link visual information.
        
        Static visual data (mesh paths, scales, names) is cached on first call
        per body. Only dynamic data (poses) is refreshed each call, eliminating
        ~hundreds of dict/tuple/string allocations per frame.
        """
        # ── Build or retrieve cached template ────────────────────────
        if not hasattr(self, '_links_info_cache'):
            self._links_info_cache = {}
        
        if body_id not in self._links_info_cache:
            cache = []
            link_indices = {
                p.getBodyInfo(body_id, physicsClientId=self.sim_id)[0].decode("utf-8"): -1,
            }
            for idx in range(p.getNumJoints(body_id, physicsClientId=self.sim_id)):
                joint_info = p.getJointInfo(body_id, idx, physicsClientId=self.sim_id)
                link_indices[joint_info[12].decode("utf-8")] = idx

            for visual_info in self.pb_body_visual_info.get(body_id, []):
                link_name = visual_info.get('link_name', '')
                if link_name not in link_indices:
                    continue
                cache.append({
                    '_link_idx': link_indices[link_name],
                    'name': link_name,
                    'scale': visual_info.get('scale', [1.0, 1.0, 1.0]),
                    'mesh_path': visual_info.get('mesh_path', ''),
                    'visual_offset_position': visual_info.get(
                        'visual_offset_position', [0.0, 0.0, 0.0],
                    ),
                    'visual_offset_orientation': visual_info.get(
                        'visual_offset_orientation', [0.0, 0.0, 0.0, 1.0],
                    ),
                    # Dynamic fields — will be updated in-place below
                    'position': (0.0, 0.0, 0.0),
                    'orientation': (0.0, 0.0, 0.0, 1.0),
                })

            visual_data = [] if cache else p.getVisualShapeData(
                body_id,
                physicsClientId=self.sim_id,
            )
            
            for item in visual_data:
                link_idx = item[1]
                visual_geometry_type = item[2]
                dimensions = item[3]
                mesh_path = item[4].decode("utf-8") if item[4] else ""
                local_pos = item[5]
                local_orn = item[6]
                
                if visual_geometry_type == p.GEOM_BOX:
                    mesh_path = "primitive:box"
                    scale = dimensions
                elif visual_geometry_type == p.GEOM_SPHERE:
                    mesh_path = "primitive:sphere"
                    scale = dimensions
                elif visual_geometry_type == p.GEOM_CYLINDER:
                    mesh_path = "primitive:cylinder"
                    scale = (dimensions[1], dimensions[1], dimensions[0])
                elif visual_geometry_type == p.GEOM_CAPSULE:
                    mesh_path = "primitive:capsule"
                    scale = (dimensions[1], dimensions[1], dimensions[0])
                else:
                    if mesh_path and not mesh_path.startswith("file://"):
                        mesh_path = "file://" + mesh_path
                    scale = dimensions
                
                # Resolve link name (static)
                if link_idx == -1:
                    link_name = p.getBodyInfo(body_id, physicsClientId=self.sim_id)[0].decode("utf-8")
                else:
                    joint_info = p.getJointInfo(body_id, link_idx, physicsClientId=self.sim_id)
                    link_name = joint_info[12].decode("utf-8")
                
                # Cache static info + link_idx for dynamic pose lookup
                cache.append({
                    '_link_idx': link_idx,
                    'name': link_name,
                    'scale': scale,
                    'mesh_path': mesh_path,
                    'visual_offset_position': local_pos,
                    'visual_offset_orientation': local_orn,
                    # Dynamic fields — will be updated in-place below
                    'position': (0.0, 0.0, 0.0),
                    'orientation': (0.0, 0.0, 0.0, 1.0),
                })
            self._links_info_cache[body_id] = cache
        
        # ── Update dynamic pose data in-place ────────────────────────
        cache = self._links_info_cache[body_id]
        for entry in cache:
            link_idx = entry['_link_idx']
            if link_idx == -1:
                com_pos, com_orn = p.getBasePositionAndOrientation(body_id, physicsClientId=self.sim_id)
                dyn_info = p.getDynamicsInfo(body_id, -1, physicsClientId=self.sim_id)
                inv_local_pos, inv_local_orn = p.invertTransform(dyn_info[3], dyn_info[4])
                pos, rot = p.multiplyTransforms(com_pos, com_orn, inv_local_pos, inv_local_orn)
            else:
                link_state = p.getLinkState(body_id, link_idx, physicsClientId=self.sim_id)
                pos = link_state[4]
                rot = link_state[5]
            entry['position'] = pos
            entry['orientation'] = rot
        
        return cache

    # ── Visual helpers ────────────────────────────────────────────────
    def set_body_color(self, body_id, rgba):
        """Set the visual colour of every link in *body_id*."""
        p.changeVisualShape(body_id, -1, rgbaColor=rgba,
                            physicsClientId=self.sim_id)

    # ── Lifecycle ─────────────────────────────────────────────────────
    def disconnect(self):
        """Disconnect the PyBullet physics client."""
        for materialized_urdf in self._materialized_urdfs.values():
            try:
                os.unlink(materialized_urdf)
            except FileNotFoundError:
                pass
        self._materialized_urdfs.clear()
        p.disconnect(self.sim_id)
