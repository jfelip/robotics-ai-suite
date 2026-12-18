# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import pybullet as p
import numpy as np
import time
import xml.etree.ElementTree as ET
from . import robotics_utils as ru
from PIL import Image
from matplotlib import cm
import transforms3d as tf3d
from .pybullet_draw import draw_text


def init_physics(use_gui, timestep=0.01, physicsClientId=0, n_substeps=1):
    print(f"Initializing Pybullet with timestep: {timestep}/{n_substeps}={timestep/float(n_substeps)} and GUI: {use_gui}")
    pType = p.GUI
    if not use_gui:
        pType = p.DIRECT

    sim_id = p.connect(pType)

    p.setPhysicsEngineParameter(
        fixedTimeStep=timestep,
        # Physics engine timestep in fraction of seconds, each time you call 'stepSimulation'.Same as 'setTimeStep'
        numSolverIterations=100,  # Choose the number of constraint solver iterations.
        useSplitImpulse=0,
        # Advanced feature, only when using maximal coordinates: split the positional constraint solving and velocity
        # constraint solving in two stages, to prevent huge penetration recovery forces.
        splitImpulsePenetrationThreshold=0.01,
        # Related to 'useSplitImpulse': if the penetration for a particular contact constraint is less than this
        # specified threshold, no split impulse will happen for that contact.
        numSubSteps=n_substeps,
        # Subdivide the physics simulation step further by 'numSubSteps'. This will trade performance over accuracy.
        collisionFilterMode=0,
        # Use 0 for default collision filter: (group A&maskB) AND (groupB&maskA). Use 1 to switch to the OR collision
        # filter: (group A&maskB) OR (groupB&maskA)
        contactBreakingThreshold=0.02,
        # Contact points with distance exceeding this threshold are not processed by the LCP solver. In addition,
        # AABBs are extended by this number. Defaults to 0.02 in Bullet 2.x.
        maxNumCmdPer1ms=0,  # Experimental: add 1ms sleep if the number of commands executed exceed this threshold.
        enableFileCaching=1,  # Set to 0 to disable file caching, such as .obj wavefront file loading
        restitutionVelocityThreshold=0.01,  # If relative velocity is below this threshold, restitution will be zero.
        erp=0.9,
        # Constraint error reduction parameter (non-contact, non-friction)
        # Details: http://www.ode.org/ode-latest-userguide.html#sec_3_7_0
        contactERP=0.2,  # Contact error reduction parameter
        frictionERP=0.2,  # Friction error reduction parameter (when positional friction anchors are enabled)
        enableConeFriction=0,
        # Set to 0 to disable implicit cone friction and use pyramid approximation (cone is default)
        deterministicOverlappingPairs=0,
        # Set to 0 to disable sorting of overlapping pairs (backward compatibility setting).
        physicsClientId=sim_id
    )
    p.setGravity(0, 0, -9.81, physicsClientId=sim_id)

    p.configureDebugVisualizer(p.COV_ENABLE_RENDERING, 1, physicsClientId=sim_id)
    return sim_id


def send_joint_pos_command(model, q, joint_indices, physicsClientId=0, lower_lim=None, upper_lim=None,
                           forces=None, kp=None, kv=None):
    if q is None:
        return

    if lower_lim is None or upper_lim is None:
        lower_lim, upper_lim = get_joint_limits(model, joint_indices, physicsClientId)

    q = np.clip(np.array(q), np.array(lower_lim), np.array(upper_lim))

    if forces is None:
        forces = np.ones(len(joint_indices)) * 1000
    kwargs = dict(
        controlMode=p.POSITION_CONTROL,
        targetPositions=q,
        forces=forces,
        physicsClientId=physicsClientId,
    )
    if kp is not None:
        kwargs["positionGains"] = kp if hasattr(kp, '__len__') else np.ones(len(joint_indices)) * kp
    if kv is not None:
        kwargs["velocityGains"] = kv if hasattr(kv, '__len__') else np.ones(len(joint_indices)) * kv
    p.setJointMotorControlArray(model, joint_indices, **kwargs)


def send_joint_vel_command(model, q_dot, joint_indices, lower_lim=None, upper_lim=None, physicsClientId=0,
                           forces=None):
    if q_dot is None:
        return

    if lower_lim is None or upper_lim is None:
        lower_lim, upper_lim = get_joint_limits(model, joint_indices, physicsClientId)

    angles = get_joint_angles(model, joint_indices, physicsClientId)
    lower_vel = np.array(lower_lim) - np.array(angles)
    upper_vel = np.array(upper_lim) - np.array(angles)
    q_dot = np.clip(q_dot, lower_vel, upper_vel)

    vel_limit = np.array(get_joint_vel_limits(model, joint_indices, physicsClientId))
    q_dot = np.clip(q_dot, -vel_limit, vel_limit)

    if forces is None:
        forces = np.ones(len(joint_indices)) * 1000
    p.setJointMotorControlArray(model,
                                joint_indices,
                                controlMode=p.VELOCITY_CONTROL,
                                targetVelocities=q_dot,
                                forces=forces,
                                physicsClientId=physicsClientId
                                )


def send_joint_eff_command(model, tau, joint_indices, physicsClientId=0):
    # Disable position/velocity controllers to enable torque control
    p.setJointMotorControlArray(model,
                                joint_indices,
                                controlMode=p.VELOCITY_CONTROL,
                                targetVelocities=np.zeros(len(joint_indices)),
                                forces=np.zeros(len(joint_indices)),
                                physicsClientId=physicsClientId
                                )

    p.setJointMotorControlArray(model,
                                joint_indices,
                                controlMode=p.TORQUE_CONTROL,
                                forces=tau if tau is not None else np.zeros(len(joint_indices)),
                                physicsClientId=physicsClientId
                                )


def parse_mimic_joints_from_urdf(urdf_path):
    """Parse mimic joint relationships from a URDF file.

    Returns a dict mapping mimic joint names to their parent joint name,
    multiplier and offset::

        {
            "left_inner_knuckle_joint": {
                "parent": "finger_joint",
                "multiplier": -1.0,
                "offset": 0.0,
            },
            ...
        }
    """
    tree = ET.parse(urdf_path)  # nosec B314: local robot or scene model file, not untrusted input
    root = tree.getroot()
    mimic_joints = {}
    for joint_elem in root.iter("joint"):
        mimic_elem = joint_elem.find("mimic")
        if mimic_elem is not None:
            joint_name = joint_elem.get("name")
            parent_joint = mimic_elem.get("joint")
            multiplier = float(mimic_elem.get("multiplier", "1.0"))
            offset = float(mimic_elem.get("offset", "0.0"))
            mimic_joints[joint_name] = {
                "parent": parent_joint,
                "multiplier": multiplier,
                "offset": offset,
            }
    return mimic_joints


def get_mimic_joint_index_map(model, urdf_path, physicsClientId=0):
    """Build mimic joint map using PyBullet joint indices.

    Parses the URDF for ``<mimic>`` tags and resolves joint names to their
    PyBullet indices so the result can be used directly with
    :func:`get_random_joint_values`.

    Returns a dict mapping mimic joint index to
    ``{"parent_idx": int, "multiplier": float, "offset": float}`` or an
    empty dict if *urdf_path* is ``None`` or there are no mimic joints.
    """
    if urdf_path is None:
        return {}
    mimic_info = parse_mimic_joints_from_urdf(urdf_path)
    if not mimic_info:
        return {}

    # Build name -> index lookup for all joints in the model
    name_to_idx = {}
    for i in range(p.getNumJoints(model, physicsClientId=physicsClientId)):
        name = str(p.getJointInfo(model, i, physicsClientId=physicsClientId)[1], "utf-8")
        name_to_idx[name] = i

    mimic_map = {}
    for joint_name, info in mimic_info.items():
        child_idx = name_to_idx.get(joint_name)
        parent_idx = name_to_idx.get(info["parent"])
        if child_idx is not None and parent_idx is not None:
            mimic_map[child_idx] = {
                "parent_idx": parent_idx,
                "multiplier": info["multiplier"],
                "offset": info["offset"],
            }
    return mimic_map


def get_actuable_joint_indices(model, physicsClientId=0):
    actuated_joint_list = []
    for i in range(0, p.getNumJoints(model, physicsClientId=physicsClientId)):
        info = p.getJointInfo(model, i, physicsClientId=physicsClientId)
        if not info[2] == p.JOINT_FIXED:
            actuated_joint_list.append(i)

    return actuated_joint_list


def get_joint_limits(model, joint_indices, physicsClientId=0):
    joint_info = []
    if joint_indices is None:
        joint_indices = range(0, p.getNumJoints(model, physicsClientId=physicsClientId))
    for i in joint_indices:
        joint_info.append(p.getJointInfo(model, i, physicsClientId=physicsClientId))  # Get all joint limits

    upper_limit = []
    lower_limit = []
    for j in joint_info:
        upper_limit.append(j[9])
        lower_limit.append(j[8])

    return lower_limit, upper_limit


def get_actuable_joint_limits(model, physicsClientId=0):
    actuated_joints = get_actuable_joint_indices(model, physicsClientId)

    joint_info = []
    for i in actuated_joints:
        joint_info.append(p.getJointInfo(model, i, physicsClientId=physicsClientId))  # Get all joint limits

    upper_limit = []
    lower_limit = []
    for j in joint_info:
        upper_limit.append(j[9])
        lower_limit.append(j[8])

    return lower_limit, upper_limit


def get_actuable_joint_vel_limits(model, physicsClientId=0):
    actuated_joints = get_actuable_joint_indices(model, physicsClientId)
    joint_info = []
    for i in actuated_joints:
        joint_info.append(p.getJointInfo(model, i, physicsClientId=physicsClientId))  # Get all joint limits

    limits = []
    for j in joint_info:
        limits.append(j[11])

    return limits


def get_joint_vel_limits(model, joint_indices=None, physicsClientId=0):
    joint_info = []
    if joint_indices is None:
        joint_indices = range(0, p.getNumJoints(model, physicsClientId=physicsClientId))
    for i in joint_indices:
        joint_info.append(p.getJointInfo(model, i, physicsClientId=physicsClientId))  # Get all joint limits

    limits = []
    for j in joint_info:
        limits.append(j[11])

    return limits


def get_joint_name(model, joint_index, physicsClientId=0):
    return str(p.getJointInfo(model, joint_index, physicsClientId)[1], "utf-8")


def get_joint_id(model, joint_name, physicsClientId=0):
    for i in range(p.getNumJoints(model, physicsClientId=physicsClientId)):
        if get_joint_name(model, i, physicsClientId=physicsClientId) == joint_name:
            return i
    return -1


def get_joint_names(model, joint_indices=None, physicsClientId=0):
    names = list()
    if joint_indices is None:
        joint_indices = range(0, p.getNumJoints(model, physicsClientId=physicsClientId))
    for idx in joint_indices:
        names.append(str(p.getJointInfo(model, idx, physicsClientId)[1], "utf-8"))
    return names


def get_joint_states(model, joint_indices, physicsClientId):
    states = p.getJointStates(model, joint_indices, physicsClientId)
    pos = []
    vel = []
    eff = []

    if states in None:
        return pos, vel, eff

    for state in states:
        pos.append(state[0])
        vel.append(state[1])
        eff.append(state[3])
    return pos, vel, eff


def get_joint_angles(model, joint_indices, physicsClientId):
    states = p.getJointStates(model, joint_indices, physicsClientId)
    angles = []

    if states is None:
        return angles

    for state in states:
        angles.append(state[0])
    return angles


def get_actuable_joint_angles(model, physicsClientId):
    actuated_joints = get_actuable_joint_indices(model, physicsClientId)
    states = p.getJointStates(model, actuated_joints, physicsClientId)
    angles = []

    if states is None:
        return angles

    for state in states:
        angles.append(state[0])
    return angles


def get_actuable_joint_velocities(model, physicsClientId):
    actuated_joints = get_actuable_joint_indices(model, physicsClientId)
    states = p.getJointStates(model, actuated_joints, physicsClientId)
    velocities = []

    if states is None:
        return velocities

    for state in states:
        velocities.append(state[1])
    return velocities


def get_joint_velocities(model, joint_indices, physicsClientId):
    states = p.getJointStates(model, joint_indices, physicsClientId)
    velocities = []

    if states is None:
        return velocities

    for state in states:
        velocities.append(state[1])
    return velocities


def set_joint_angles(model, joint_vals, physicsClientId, joint_indices=None, joint_vel=None):
    if joint_indices is None:
        joint_indices = get_actuable_joint_indices(model, physicsClientId)
    if joint_vel is None:
        joint_vel = get_joint_velocities(model, joint_indices, physicsClientId)
    assert len(joint_vals) == len(joint_indices) == len(joint_vel), (f"Got ({len(joint_vals)}) Joint values, "
                                                                     f"({len(joint_indices)}) indices and  "
                                                                     f"({len(joint_vel)})velocities. "
                                                                     f"Must have the same length")
    for i, val, vel in zip(joint_indices, joint_vals, joint_vel):
        p.resetJointState(model, i, val, vel, physicsClientId=physicsClientId)


def get_all_joint_angles(model, physicsClientId):
    states = p.getJointStates(model, range(0, p.getNumJoints(model, physicsClientId=physicsClientId)), physicsClientId=physicsClientId)
    angles = []

    if states is None:
        return angles

    for state in states:
        angles.append(state[0])
    return angles


def get_eef_position(model, eef_link, physicsClientId):
    res = p.getLinkState(model, eef_link, physicsClientId=physicsClientId)
    return res[0]


def get_eef_orientation(model, eef_link, physicsClientId):
    res = p.getLinkState(model, eef_link, physicsClientId=physicsClientId)
    return res[1]


def get_base_position(model, physicsClientId):
    pos, rot = p.getBasePositionAndOrientation(model, physicsClientId=physicsClientId)
    return pos


def get_base_orientation(model, physicsClientId):
    pos, rot = p.getBasePositionAndOrientation(model, physicsClientId=physicsClientId)
    return rot


def get_ik_solutions(model, eeffLink, goal, physicsClientId=0):
    pos = [0, 0, 0]
    rot = [0, 0, 0, 1]
    if len(goal) == 3:
        pos = goal
    elif len(goal) == 7:
        pos = goal[0:3]
        rot = goal[3:]
    else:
        return []

    lower, upper = get_joint_limits(model, physicsClientId=physicsClientId)
    rest = [0] * len(lower)
    ranges = [10000] * len(lower)
    # for i in range(0, len(lower)):
    #     ranges.append(upper[i] - lower[i])

    return p.calculateInverseKinematics(model, eeffLink, pos,
                                        lowerLimits=lower, upperLimits=upper, jointRanges=ranges, restPoses=rest,
                                        physicsClientId=physicsClientId)


def get_random_joint_values(model, physicsClientId, mimic_map=None):
    """Generate random joint values respecting mimic relationships.

    Args:
        model: PyBullet body unique id.
        physicsClientId: PyBullet physics client id.
        mimic_map: Optional dict from :func:`get_mimic_joint_index_map`.
            When provided, mimic joints are computed from their parent joint
            value using ``q = multiplier * q_parent + offset`` instead of
            being sampled independently.

    Returns:
        numpy array of random joint values for all actuable joints.
    """
    actuable_indices = get_actuable_joint_indices(model, physicsClientId)
    min_val, max_val = get_actuable_joint_limits(model, physicsClientId)
    joint_values = np.random.rand(len(min_val)) * (np.array(max_val) - np.array(min_val)) + np.array(min_val)

    if mimic_map:
        # Build a mapping from actuable list position to joint index
        idx_to_pos = {idx: pos for pos, idx in enumerate(actuable_indices)}
        for mimic_idx, info in mimic_map.items():
            mimic_pos = idx_to_pos.get(mimic_idx)
            parent_pos = idx_to_pos.get(info["parent_idx"])
            if mimic_pos is not None and parent_pos is not None:
                joint_values[mimic_pos] = (
                    info["multiplier"] * joint_values[parent_pos] + info["offset"]
                )

    return joint_values


def get_base_pose(model, physicsClientId):
    pos, rot = p.getBasePositionAndOrientation(model, physicsClientId=physicsClientId)
    return np.concatenate((np.array(pos), np.array(rot)))


def get_eef_pose(model, eef_link, physicsClientId):
    pos = get_eef_position(model, eef_link, physicsClientId)
    rot = get_eef_orientation(model, eef_link, physicsClientId)
    return np.concatenate((np.array(pos), np.array(rot)))


def get_ik_jac_pinv_ns(model, eef_link, target, joint_ini=[], cmd_sec=[], max_time=0.1, pos_error_threshold=0.001,
                       rot_error_threshold=0.01, physicsClientId=0, debug=False):
    """
    :param model: Unique id for the model used
    :param eef_link: End effector link index in the model
    :param target: Desired position/pose for the end effector. The solver will use either a 3D vector specifying the
     target position or a 7D vector, describing the 3D target position and its orientation in quaternion form [x,y,z,w].
     The solver will use the unconstrained DOFs to satisfy the secondary objective.
    :param joint_ini: Starting joint values for the iterative solver. If not specified a random value will be used.
    :param cmd_sec: Desired joint values defining the secondary objective.
    :param max_time: Max time allowed for the solver to generate a solution.
    :param pos_error_threshold: Acceptable distance from the end effector to the target to consider a solution found.
    :param rot_error_threshold: Acceptable angular distance from the end effector orientation to the target orientation.
    :return: Joint values that position the end effector at the desired target pose.
    """
    # p.configureDebugVisualizer(p.COV_ENABLE_RENDERING, 0, physicsClientId=physicsClientId)

    current_joint_values = get_actuable_joint_angles(model, physicsClientId=physicsClientId)

    if len(joint_ini) == 0:
        joint_ini = get_random_joint_values(model, physicsClientId=physicsClientId)

    if len(cmd_sec) == 0:
        cmd_sec = np.zeros(len(joint_ini))

    pos_err = pos_error_threshold + 10
    rot_err = rot_error_threshold + 10
    start_time = time.time()
    sol = joint_ini
    set_joint_angles(model, sol, physicsClientId=physicsClientId)
    num_it = 0
    pos_only = False

    if target is None:
        raise ValueError("target is None")
    elif len(target) == 3:
        pos_only = True
        target = np.concatenate((target, np.array([0, 0, 0, 1])))
    elif len(target) != 7:
        raise ValueError("target: Desired position/pose for the end effector. The solver will use either a 3D vector " +
                         "specifying the target position or a 7D vector, describing the 3D target position and its " +
                         "orientation in quaternion form [x,y,z,w]. The solver will use the unconstrained DOFs to " +
                         "satisfy the secondary objective.Target pose invalid dimensions: " + str(target))

    while pos_err > pos_error_threshold or (rot_err > rot_error_threshold and not pos_only):
        # Obtain the twist that moves the end effector to the target pose in a unit time
        pose = get_eef_pose(model, eef_link, physicsClientId=physicsClientId)
        twist = ru.get_twist_from_two_poses(target=target, origin=pose)

        if pos_only:
            joint_delta = CartToJntVel(model, eef_link, twist[0:3], cmd_sec, physicsClientId=physicsClientId)
        else:
            joint_delta = CartToJntVel(model, eef_link, twist, cmd_sec, physicsClientId=physicsClientId)

        sol = sol + joint_delta
        set_joint_angles(model, sol, physicsClientId=physicsClientId)
        eef_pos = get_eef_position(model, eef_link, physicsClientId=physicsClientId)
        eef_rot = get_eef_orientation(model, eef_link, physicsClientId=physicsClientId)

        pos_err = np.sqrt(np.matmul((target[0:3] - eef_pos), (target[0:3] - eef_pos).transpose()))
        rot_err = ru.get_angle_from_two_quaternions(target[3:], eef_rot)
        elapsed_time = time.time() - start_time
        num_it = num_it + 1

        if elapsed_time > max_time:
            break

    # Leave the robot state as it was before the IK computation
    set_joint_angles(model, current_joint_values, physicsClientId=physicsClientId)
    p.configureDebugVisualizer(p.COV_ENABLE_RENDERING, 1, physicsClientId=physicsClientId)
    if debug:
        print("Iters: %d | pos_err: %2.5f | rot_err: %2.5f | time: %2.4f" % (num_it, pos_err, rot_err, elapsed_time))
    return sol


def CartToJntVel(model, eef_link, cmd, cmd_sec=[], physicsClientId=0):
    """
    :param model: Unique id for the model used
    :param eef_link: End effector link index in the model
    :param cmd: Desired end-effector twist in model base frame
    :param cmd_sec: Desired joint values for the secondary objective controller
    :param physicsClientId: pybullet physics client id. For simultaneous usage of multiple simulation instances
    :return: Joint velocity commands to achieve desired velocity at the tip
    """

    # TODO: Depending on the pybullet version the calculateJacobian function needs all joint values or
    # only the joints that are actuated

    # Use all joint values
    # pos = get_all_joint_angles(model, physicsClientId)
    # vel = [0] * len(pos)
    # acc = [0] * len(pos)

    # Use only actuated joint values
    pos_act = get_actuable_joint_angles(model, physicsClientId)
    vel = [0] * len(pos_act)
    acc = [0] * len(pos_act)
    

    Jt, Jr = p.calculateJacobian(bodyUniqueId=model, linkIndex=eef_link, localPosition=[0, 0, 0],
                        objPositions=pos_act, objVelocities=vel, objAccelerations=acc,
                        physicsClientId=physicsClientId)

    Jt_pinv = np.linalg.pinv(Jt)
    q_dot_lin = np.dot(Jt_pinv, cmd[0:3])

    # Compute the velocity to move the joints to its resting state and project it to the Jacobian nullspace to ensure
    # that joint velocities do not impact the primary task controller
    # TODO: This nullspace controller needs to be adapted when the orientation is also part of the command and include
    # the rotational jacobian into the computation.
    # if len(cmd_sec) != 0:
    #     J_ns = np.eye(Jt_pinv.shape[0]) - np.dot(Jt_pinv, Jt)
    #     q_dot_ns = np.dot(J_ns, (np.array(cmd_sec) - np.array(pos_act)))
    #     q_dot_lin = q_dot_lin + q_dot_ns

    # TODO: Verify the rotational jacobian
    if len(cmd) == 6:
        J_pinv = np.linalg.pinv(np.array(Jr))
        q_dot_rot = np.dot(J_pinv, cmd[3:])
        # return q_dot_lin
        return q_dot_lin + q_dot_rot
    elif len(cmd) == 3:
        return q_dot_lin
    else:
        raise Exception("Command dimensions must be 3 or 6")


# TODO: Implementation required
def CartToJntEff(model, eef_link, cmd, cmd_sec=[], physicsClientId=0):
    """
    :param model: Unique id for the commanded model
    :param cmd: Desired end-effector force/torque in model base frame
    :return: Joint torque commands to achieve desired force at the tip
    """
    raise NotImplementedError


def test_motion_ranges(model, n_iter, sim_id=0):
    speed = 0.02
    p_gain = 0.001
    time_step = 0.01

    for i in get_actuable_joint_indices(model, sim_id):
        p.setJointMotorControl2(model, i, p.POSITION_CONTROL, 0, p_gain, physicsClientId=sim_id)

    lower, upper = get_actuable_joint_limits(model, sim_id)
    for it in range(n_iter):
        for i in get_actuable_joint_indices(model, sim_id):
            for ang in np.arange(lower[i], upper[i], speed):
                p.removeAllUserDebugItems(physicsClientId=sim_id)
                draw_text("Jnt idx: " + str(i) + " Angle: " + str(ang), [0, 0, 1], sim_id)
                p.setJointMotorControl2(model, i, p.POSITION_CONTROL, ang, p_gain, physicsClientId=sim_id)
                sim_time = 0.0
                time_end = sim_time + 2
                while sim_time < time_end:
                    p.stepSimulation(physicsClientId=sim_id)
                    sim_time = sim_time + time_step
            p.setJointMotorControl2(model, i, p.POSITION_CONTROL, 0, p_gain, physicsClientId=sim_id)


def execute_command(model, cmd, cmd_type, cmd_sec=[], physicsClientId=0, eef_link=-1, joint_indices=None, lower_lim=None, upper_lim=None):
    if joint_indices is None:
        joint_indices = get_actuable_joint_indices(model, physicsClientId)

    if lower_lim is None or upper_lim is None:
        lower_lim, upper_lim = get_actuable_joint_limits(model, physicsClientId)

    # If the command comes in cartesian space convert it to joint space
    if cmd_type == "cart_pos":
        joint_cmd = CartToJntVel(model, eef_link, cmd, cmd_sec, physicsClientId)
        send_joint_vel_command(model, joint_cmd, joint_indices, physicsClientId=physicsClientId, lower_lim=lower_lim, upper_lim=upper_lim)
    elif cmd_type == "cart_vel":
        joint_cmd = CartToJntVel(model, eef_link, cmd, cmd_sec, physicsClientId)
        send_joint_vel_command(model, joint_cmd, joint_indices, physicsClientId=physicsClientId, lower_lim=lower_lim, upper_lim=upper_lim)
    elif cmd_type == "cart_eff":
        joint_cmd = CartToJntEff(model, eef_link, cmd, cmd_sec, physicsClientId)
        send_joint_eff_command(model, joint_cmd, joint_indices, physicsClientId=physicsClientId)
    elif cmd_type == "joint_pos":
        joint_cmd = cmd
        send_joint_pos_command(model, cmd, joint_indices, physicsClientId=physicsClientId)
    elif cmd_type == "joint_vel":
        joint_cmd = cmd
        send_joint_vel_command(model, cmd, joint_indices, physicsClientId=physicsClientId)
    elif cmd_type == "joint_eff":
        joint_cmd = cmd
        send_joint_eff_command(model, cmd, joint_indices, physicsClientId=physicsClientId)
    else:
        raise Exception(" Unknown control mode:" + cmd_type)

    return joint_cmd

def disable_always_on_self_collisions(bodyUniqueId, physicsClientId=0, rate=0.8, iterations=1000, debug=False, urdf_path=None):
    """Detect and disable link pairs that are always (or mostly) in self-collision.

    Randomly samples joint configurations, steps the simulation and records
    which link pairs are in contact.  Pairs whose contact ratio exceeds
    *rate* are disabled via ``p.setCollisionFilterPair``.

    Args:
        urdf_path: Optional path to the URDF file.  When provided, mimic
            joint relationships are parsed so that the random joint sampler
            keeps kinematic linkages (e.g. Robotiq gripper fingers) in
            physically consistent configurations.
    """
    num_joints = p.getNumJoints(bodyUniqueId, physicsClientId=physicsClientId) + 1
    ini_pos, ini_rot = p.getBasePositionAndOrientation(bodyUniqueId, physicsClientId=physicsClientId)
    ini_vel = p.getBaseVelocity(bodyUniqueId, physicsClientId=physicsClientId)
    pairs = dict()

    # Parse mimic joint relationships from the URDF (if available)
    mimic_map = get_mimic_joint_index_map(bodyUniqueId, urdf_path, physicsClientId)
    if mimic_map:
        mimic_names = [get_joint_name(bodyUniqueId, idx, physicsClientId) for idx in mimic_map]
        print(f"Found {len(mimic_map)} mimic joint(s): {mimic_names}")

    print("Computing collision disable for body: %d" % bodyUniqueId)

    # Initialize pairwise dictionary
    for i in range(num_joints):
        for j in range(num_joints):
            pairs[(i,j)] = 0

    for it in range(iterations):
        # Set joints to a valid random value (respecting mimic relationships)
        joints = get_random_joint_values(bodyUniqueId, physicsClientId=physicsClientId, mimic_map=mimic_map)
        set_joint_angles(bodyUniqueId, joints,physicsClientId=physicsClientId)

        # Step simulation to perform collision detection
        p.stepSimulation()

        # Check the joints that are in contact
        contacts = p.getContactPoints(physicsClientId=physicsClientId)
        pair_counted = set()
        for c in contacts:
            if c[1] == c[2] and c[2] == bodyUniqueId and c[3] != -1 and c[4] != -1:
                if (c[3],c[4]) in pair_counted:
                    continue
                pairs[(c[3],c[4])] = pairs[(c[3],c[4])] + 1
                pair_counted.add((c[3],c[4]))

        p.resetBasePositionAndOrientation(bodyUniqueId, ini_pos, ini_rot)
        p.resetBaseVelocity(bodyUniqueId, ini_vel)
        set_joint_angles(bodyUniqueId, np.zeros(joints.shape), joint_vel=np.zeros(joints.shape), physicsClientId=physicsClientId)

    disable_pairs = []
    for key,value in pairs.items():
        joint_rate = value / float(iterations)
        if joint_rate >= rate:
            link_1_name = get_link_name(bodyUniqueId, key[0], physicsClientId=physicsClientId)
            link_2_name = get_link_name(bodyUniqueId, key[1], physicsClientId=physicsClientId)
            print(f"Disable collision between links ({key[0]}:{link_1_name}, {key[1]}:{link_2_name}). Collision ratio: {joint_rate}")
            # Store link names instead of indices for easier manual editing
            disable_pairs.append([link_1_name, link_2_name])
            if debug:
                body_visual_data = p.getVisualShapeData(bodyUniqueId)
                p.changeVisualShape(bodyUniqueId, key[0], rgbaColor=(1, 0, 0, 1))
                p.changeVisualShape(bodyUniqueId, key[1], rgbaColor=(1, 0, 0, 1))
            p.setCollisionFilterPair(bodyUniqueIdA=bodyUniqueId, bodyUniqueIdB=bodyUniqueId, linkIndexA=key[0], linkIndexB=key[1], enableCollision=0, physicsClientId=physicsClientId)
            p.setCollisionFilterPair(bodyUniqueIdA=bodyUniqueId, bodyUniqueIdB=bodyUniqueId, linkIndexA=key[1], linkIndexB=key[0], enableCollision=0, physicsClientId=physicsClientId)
            if debug:
                time.sleep(1)
                for data in body_visual_data:
                    if data[1] == key[0]:
                        p.changeVisualShape(bodyUniqueId, key[0], rgbaColor=data[7])
                    if data[1] == key[1]:
                        p.changeVisualShape(bodyUniqueId, key[1], rgbaColor=data[7])

    return disable_pairs


def apply_disabled_collision_pairs(bodyUniqueId, pairs, physicsClientId=0):
    """
    Apply pre-computed always-on self collision disable pairs.
    
    Args:
        bodyUniqueId: PyBullet body ID
        pairs: List of [link_a, link_b] pairs. Can be:
               - Link names as strings (preferred): [["link1", "link2"], ...]
               - Link indices as integers (legacy): [[0, 1], ...]
        physicsClientId: PyBullet physics client ID
    """
    if not pairs:
        print(f"[DEBUG] apply_disabled_collision_pairs: No pairs to apply for body {bodyUniqueId}")
        return
    
    print(f"[DEBUG] apply_disabled_collision_pairs: Applying {len(pairs)} collision filter pairs to body {bodyUniqueId}")
    
    # Detect format by checking first pair
    first_pair = pairs[0]
    uses_names = isinstance(first_pair[0], str)
    print(f"[DEBUG]   Format detected: {'link names' if uses_names else 'link indices (legacy)'}")
    
    if uses_names:
        # New format: link names
        name_to_idx = get_link_name_to_index_map(bodyUniqueId, physicsClientId=physicsClientId)
        print(f"[DEBUG]   Link name to index mapping ({len(name_to_idx)} links):")
        for name, idx in sorted(name_to_idx.items(), key=lambda x: x[1]):
            print(f"          {idx:3d}: {name}")
        
        for link_a, link_b in pairs:
            idx_a = name_to_idx.get(link_a)
            idx_b = name_to_idx.get(link_b)
            
            if idx_a is None:
                print(f"[DEBUG]   WARNING: Link '{link_a}' not found in body. Skipping collision pair.")
                continue
            if idx_b is None:
                print(f"[DEBUG]   WARNING: Link '{link_b}' not found in body. Skipping collision pair.")
                continue
            
            print(f"[DEBUG]   Disabling collision: {link_a}({idx_a}) <-> {link_b}({idx_b})")
            p.setCollisionFilterPair(bodyUniqueIdA=bodyUniqueId, bodyUniqueIdB=bodyUniqueId,
                                     linkIndexA=idx_a, linkIndexB=idx_b, enableCollision=0,
                                     physicsClientId=physicsClientId)
            p.setCollisionFilterPair(bodyUniqueIdA=bodyUniqueId, bodyUniqueIdB=bodyUniqueId,
                                     linkIndexA=idx_b, linkIndexB=idx_a, enableCollision=0,
                                     physicsClientId=physicsClientId)
    else:
        # Legacy format: link indices
        for idx_a, idx_b in pairs:
            print(f"[DEBUG]   Disabling collision: link_idx {idx_a} <-> link_idx {idx_b}")
            p.setCollisionFilterPair(bodyUniqueIdA=bodyUniqueId, bodyUniqueIdB=bodyUniqueId,
                                     linkIndexA=idx_a, linkIndexB=idx_b, enableCollision=0,
                                     physicsClientId=physicsClientId)
            p.setCollisionFilterPair(bodyUniqueIdA=bodyUniqueId, bodyUniqueIdB=bodyUniqueId,
                                     linkIndexA=idx_b, linkIndexB=idx_a, enableCollision=0,
                                     physicsClientId=physicsClientId)
    
    print(f"[DEBUG] apply_disabled_collision_pairs: Done applying collision filters")


def get_link_name_to_index_map(bodyUniqueId, physicsClientId=0):
    """
    Build a mapping from link names to PyBullet link indices.
    
    Args:
        bodyUniqueId: PyBullet body ID
        physicsClientId: PyBullet physics client ID
        
    Returns:
        Dictionary mapping link names (str) to link indices (int)
    """
    name_to_idx = {}
    num_joints = p.getNumJoints(bodyUniqueId, physicsClientId=physicsClientId)
    
    # Base link is at index -1 in PyBullet
    base_name = p.getBodyInfo(bodyUniqueId, physicsClientId=physicsClientId)[0].decode("utf-8")
    name_to_idx[base_name] = -1
    
    # Each joint has an associated child link
    for joint_idx in range(num_joints):
        link_name = get_link_name(bodyUniqueId, joint_idx, physicsClientId=physicsClientId)
        name_to_idx[link_name] = joint_idx
    
    return name_to_idx


def get_link_name(model, joint_index, physicsClientId=0):
    """Get the link name for a given joint index."""
    return p.getJointInfo(model, joint_index, physicsClientId)[12].decode("utf-8")

def get_link_id(model, link_name, physicsClientId=0):
    for i in range(p.getNumJoints(model, physicsClientId=physicsClientId)):
        if get_link_name(model, i, physicsClientId=physicsClientId) == link_name:
            return i
    return -1

def get_link_matrix(robot, link_name, physicsClientId=0):
    n_joints = p.getNumJoints(robot, physicsClientId=physicsClientId)
    for i in range(n_joints):
        state = p.getJointInfo(bodyUniqueId=robot, jointIndex=i, physicsClientId=physicsClientId)
        if state:
            name = state[12].decode("utf-8")
            if name == link_name:
                lstate = p.getLinkState(bodyUniqueId=robot, linkIndex=i, physicsClientId=physicsClientId)

                rot = lstate[5]
                pos = lstate[4]
                mat = tf3d.quaternion_matrix([rot[3], rot[0], rot[1], rot[2]])
                mat[0:3, 3] = pos

                return mat


def get_camera_images(robot, link_id, fx, width, height, physicsClientId=0, renderer=p.ER_TINY_RENDERER, debug=False):
    tic = time.time()
    lstate = p.getLinkState(bodyUniqueId=robot, linkIndex=link_id, physicsClientId=physicsClientId)

    # Note, we rotate the frame to match the camera orientation
    viewMat = tf3d.affines.compose(
        lstate[4],
        np.matmul(
            tf3d.quaternions.quat2mat([lstate[5][3], lstate[5][0], lstate[5][1], lstate[5][2]]),
            tf3d.euler.euler2mat(0, 0, np.pi)
        ),
        np.ones(3),
        np.zeros(3))
    if debug:
        print("get_camera_images --> get_cam_pos: %8.6f" % (time.time() - tic))

    tic = time.time()
    camPos = viewMat[0:3, 3].reshape(-1)
    viewMat = p.computeViewMatrix(cameraEyePosition=camPos, cameraTargetPosition=camPos+viewMat[0:3, 2],
                                  cameraUpVector=-viewMat[0:3, 1], physicsClientId=physicsClientId)
    fov = 2 * np.arctan(width * .5 / fx)
    aspect = width / height
    projMat = p.computeProjectionMatrixFOV(fov=fov * (180.0 / np.pi), aspect=aspect, nearVal=0.005, farVal=100.0,
                                           physicsClientId=physicsClientId)
    if debug:
        print("get_camera_images --> get_cam_mats: %8.6f" % (time.time() - tic))

    tic = time.time()
    images = p.getCameraImage(width, height, viewMatrix=viewMat, projectionMatrix=projMat,
                              physicsClientId=physicsClientId, renderer=renderer)
    if debug:
        print("get_camera_images --> get_cam_image: %8.6f" % (time.time() - tic))

    tic = time.time()
    # Handle both numpy array and tuple return types from getCameraImage
    # images = (width, height, rgbPixels, depthPixels, segmentationMaskBuffer)
    rgb_data = images[2]
    depth_data = images[3]
    seg_data = images[4]
    
    # Convert to numpy arrays if they're not already
    if not isinstance(rgb_data, np.ndarray):
        rgb_data = np.array(rgb_data, dtype=np.uint8).reshape(height, width, 4)
    if not isinstance(depth_data, np.ndarray):
        depth_data = np.array(depth_data, dtype=np.float32).reshape(height, width)
    if not isinstance(seg_data, np.ndarray):
        seg_data = np.array(seg_data, dtype=np.int32).reshape(height, width)
    
    img_rgb = Image.frombytes(mode='RGBA', size=(rgb_data.shape[1], rgb_data.shape[0]),
                              data=rgb_data).transpose(Image.FLIP_TOP_BOTTOM)
    if debug:
        print("get_camera_images --> convert_image_rgba: %8.6f" % (time.time() - tic))

    far = 1000.0
    near = 0.01
    depth_raw = far * near / (far - (far - near) * depth_data)
    img_depth = Image.frombytes(mode='F', size=(depth_data.shape[1], depth_data.shape[0]), data=depth_raw).transpose(Image.FLIP_TOP_BOTTOM)

    img_seg = Image.frombytes(mode='I', size=(seg_data.shape[1], seg_data.shape[0]), data=seg_data).transpose(Image.FLIP_TOP_BOTTOM)
    tic = time.time()
    res = img_rgb.convert(mode="RGB")
    if debug:
        print("get_camera_images --> convert_image_rgb: %8.6f" % (time.time() - tic))
    return [res, img_depth, img_seg]


def get_depth_colormap(depth_buffer):
    depth_raw = np.frombuffer(depth_buffer.tobytes(), np.float32)
    depth_raw = np.clip(depth_raw, 0.0, 10.0) / 10.0
    depth_map = cm.gist_earth(depth_raw, bytes=True).reshape(depth_buffer.size[1],depth_buffer.size[0],4)
    return Image.fromarray(depth_map)


def get_semantic_colormap(seg_buffer, num_classes=20):
    seg_raw = np.frombuffer(seg_buffer.tobytes(), np.uint32).astype(np.float32)
    seg_raw = seg_raw/num_classes
    seg_map = cm.rainbow(seg_raw, bytes=True).reshape(seg_buffer.size[1],seg_buffer.size[0],4)
    return Image.fromarray(seg_map)


def get_joint_type_str(type):
    if type == p.JOINT_FIXED:
        return "Fixed"
    elif type == p.JOINT_REVOLUTE:
        return "Revolute"
    elif type == p.JOINT_PRISMATIC:
        return "Prismatic"
    elif type == p.JOINT_SPHERICAL:
        return "Spherical"
    elif type == p.JOINT_PLANAR:
        return "Planar"
    elif type == p.JOINT_POINT2POINT:
        return "Point2Point"
    elif type == p.JOINT_GEAR:
        return "Gear"


def print_body_info(body_id, physicsClientId=0):
    body_info = p.getBodyInfo(body_id, physicsClientId)
    str_info = ""
    str_info += f"Body ID: {body_id}\n"
    str_info += f"--| Name: {body_info[1].decode('utf-8')}\n"
    str_info += f"--| Joints: {p.getNumJoints(body_id, physicsClientId)}\n"
    for i in range(p.getNumJoints(body_id, physicsClientId)):
        joint_info = p.getJointInfo(body_id, i, physicsClientId)
        str_info += f"----| Joint ID: {joint_info[0]} | Name: {joint_info[1].decode('utf-8')}\n"
        str_info += f"------| Type: {get_joint_type_str(joint_info[2])}\n"
        str_info += f"------| Damping: {joint_info[6]} | Friction: {joint_info[7]}\n"
        str_info += f"------| Angle Limits: [{joint_info[8]} | {joint_info[9]}]\n"
        str_info += f"------| Force Limits: {joint_info[10]}\n"
        str_info += f"------| Velocity Limits: {joint_info[11]}\n"
        str_info += f"------| Link name: {joint_info[12].decode('utf-8')}\n"
        str_info += f"------| Axis: {joint_info[13]}\n"
        str_info += f"------| Parent link idx: {joint_info[16]}\n"

    return str_info
