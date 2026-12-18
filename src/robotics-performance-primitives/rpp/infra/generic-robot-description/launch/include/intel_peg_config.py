# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Map a robot contract to the parameters of the intel_peg differential IK node.

The node of a joint group is configured in layers, each one overriding the
previous: the node defaults, STACK_DEFAULTS, the contract keys listed in
CONTRACT_PARAMETERS, and the values set by the launch file that starts the
node. A contract key that is not set leaves the default.
"""

import json
import os
import tempfile
from collections.abc import Callable
from typing import Any

import yaml
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

PACKAGE = 'policy_execution_guardrails'
LAUNCH_FILE = 'intel_peg.launch.py'
# Node parameter arguments of LAUNCH_FILE, applied over its parameters file.
LAUNCH_FILE_PARAMETER_ARGUMENTS = (
    'robot_urdf', 'base_frame', 'ee_frame', 'method', 'cpu_affinity', 'background_cpu_affinity')
# intel_peg is the flagship flavor, the same solver as intel_peg_dense_cached_rr.
METHODS = ('intel_peg', 'intel_peg_dense_cached_rr', 'intel_peg_dense_cached', 'intel_peg_dense')
TRUE_VALUES = ('true', '1', 'yes', 'on')


def _bool(value: Any) -> bool:
    return str(value).strip().lower() in TRUE_VALUES


def _floats(values: Any) -> list[float]:
    return [float(value) for value in values]


def _float_csv(text: Any) -> list[float]:
    """Parse a comma-separated launch argument such as '0,0,-0.3'."""
    return [float(value) for value in str(text).strip().strip('[]').split(',') if value.strip()]


# Defaults of the robot stacks that differ from the node defaults: the ESDF
# input is opt-in, with ESDF_ENABLE_SUBSCRIPTION.
STACK_DEFAULTS = {'enable_esdf_subscription': False}

# Contract key -> (node parameter, conversion).
CONTRACT_PARAMETERS: dict[str, tuple[str, Callable[[Any], Any]]] = {
    'IK_METHOD': ('method', str),
    'IK_PUB_RATE': ('rate', int),
    'IK_OUTPUT_RATE': ('output_rate', float),
    'IK_CMD_TIMEOUT_SEC': ('cmd_timeout', float),
    'IK_SHOW_STATS': ('show_stats', _bool),
    'IK_MAX_CONSECUTIVE_SAFETY_ERRORS': ('max_consecutive_safety_errors', int),
    'IK_DEACTIVATION_ZERO_DURATION_SEC': ('deactivation_zero_duration_sec', float),
    'IK_DEACTIVATION_RAMP_DURATION_SEC': ('deactivation_ramp_duration_sec', float),
    'IK_RECOVERY_TIMEOUT_SEC': ('recovery_timeout_sec', float),
    'IK_RECOVERY_MIN_ESCAPE_SCALE': ('recovery_min_escape_scale', float),
    'IK_RECOVERY_EXIT_CLEARANCE': ('recovery_exit_clearance', float),
    'IK_RECOVERY_MAX_JOINT_SPEED': ('recovery_max_joint_speed', float),
    'IK_RECOVERY_MAX_JOINT_ACCELERATION': ('recovery_max_joint_acceleration', float),
    'IK_JOINT_RESTING_POSITIONS': ('joint_resting_positions', _floats),
    'IK_JOINT_LIMIT_DAMPING_RANGE': ('joint_limit_damping_range', float),
    'IK_JOINT_LIMIT_DAMPING_GAIN': ('joint_limit_damping_gain', float),
    'IK_JOINT_LIMIT_HARD_STOP_MARGIN': ('joint_limit_hard_stop_margin', float),
    'IK_MAX_JOINT_ACCELERATION_LIMITS': ('peg_max_joint_acceleration_limits', _floats),
    'IK_MAX_JOINT_JERK_LIMITS': ('peg_max_joint_jerk_limits', _floats),
    'IK_QP_NULL_SPACE_WEIGHT': ('qp_null_space_weight', float),
    'IK_QP_REGULARISATION': ('qp_regularisation', float),
    'IK_DLS_DAMPING': ('peg_dls_damping', float),
    'IK_PEG_PRIMARY_SOLVER': ('peg_primary_solver', str),
    'IK_PEG_PRIMARY_ORIENTATION_WEIGHT': ('peg_primary_orientation_weight', float),
    'IK_PEG_JOINT_SPEED_LIMIT': ('peg_joint_speed_limit', float),
    'IK_PEG_JOINT_UPPER_LIMIT_CAPS': ('peg_joint_upper_limit_caps', _floats),
    'IK_PEG_NULL_SPACE_JOINT_WEIGHTS': ('peg_null_space_joint_weights', _floats),
    'IK_PEG_NULL_SPACE_GAIN': ('null_space_gain', float),
    'IK_PEG_JOINT_LIMIT_GAIN': ('joint_limit_gain', float),
    'IK_PEG_QP_RHO': ('peg_qp_rho', float),
    'IK_PEG_QP_SIGMA': ('peg_qp_sigma', float),
    'IK_PEG_QP_EPS_ABS': ('peg_qp_eps_abs', float),
    'IK_PEG_QP_EPS_REL': ('peg_qp_eps_rel', float),
    'IK_PEG_QP_MAX_ITERATIONS': ('peg_qp_max_iterations', int),
    'IK_PEG_CBF_ALPHA': ('collision_cbf_alpha', float),
    'IK_PEG_CBF_ESCAPE_VELOCITY': ('peg_cbf_escape_velocity', float),
    'IK_PEG_CBF_ESCAPE_ALPHA': ('peg_cbf_escape_alpha', float),
    'IK_PEG_CBF_MAX_AVOIDANCE_VELOCITY': ('peg_cbf_max_avoidance_velocity', float),
    'IK_PEG_SAFETY_FILTER_ENABLED': ('peg_safety_filter_enabled', _bool),
    'IK_PEG_ENABLE_JOINT_POSITION_LIMITS': ('peg_enable_joint_position_limits', _bool),
    'IK_PEG_ENABLE_JOINT_VELOCITY_LIMITS': ('peg_enable_joint_velocity_limits', _bool),
    'IK_PEG_ENABLE_ACCELERATION_LIMITS': ('peg_enable_acceleration_limits', _bool),
    'IK_PEG_ENABLE_JERK_LIMITS': ('peg_enable_jerk_limits', _bool),
    'IK_PEG_COLLISION_UPDATE_PERIOD': ('peg_collision_update_period', int),
    'IK_PEG_COLLISION_ENV_PAIR_BUDGET': ('peg_collision_env_pair_budget', int),
    'IK_PEG_COLLISION_SELF_PAIR_BUDGET': ('peg_collision_self_pair_budget', int),
    'IK_PEG_COLLISION_MAX_ROW_AGE': ('peg_collision_max_row_age', int),
    'IK_PEG_TRACE_ENABLED': ('peg_trace_enabled', _bool),
    'IK_PEG_TRACE_RATE': ('peg_trace_rate', float),
    'IK_PEG_TRACE_QUEUE_CAPACITY': ('peg_trace_queue_capacity', int),
    'COLLISION_INFLUENCE_DISTANCE': ('collision_influence_distance', float),
    'COLLISION_MIN_DISTANCE': ('collision_min_distance', float),
    'SELF_COLLISION_INFLUENCE_DISTANCE': ('self_collision_influence_distance', float),
    'SELF_COLLISION_MIN_DISTANCE': ('self_collision_min_distance', float),
    'COLLISION_VELOCITY_MODULATION_ENABLED': ('collision_velocity_modulation_enabled', _bool),
    'COLLISION_VELOCITY_JOINT_SPEED_SCALE': ('collision_velocity_joint_speed_scale', float),
    'COLLISION_VELOCITY_REACTION_TIME': ('collision_velocity_reaction_time', float),
    'COLLISION_VELOCITY_BRAKING_ACCELERATION': ('collision_velocity_braking_acceleration', float),
    'COLLISION_VELOCITY_MIN_DISTANCE_TIME': ('collision_velocity_min_distance_time', float),
    'COLLISION_VELOCITY_MAX_INFLUENCE_DISTANCE': (
        'collision_velocity_max_influence_distance', float),
    'COLLISION_VELOCITY_MAX_MIN_DISTANCE': ('collision_velocity_max_min_distance', float),
    'COLLISION_VELOCITY_SEARCH_BANDS': ('collision_velocity_search_bands', int),
    'ESDF_ENABLE_SUBSCRIPTION': ('enable_esdf_subscription', _bool),
    'ESDF_VOLUME_TOPIC': ('esdf_volume_topic', str),
    'ESDF_FRAME_ID': ('esdf_frame_id', str),
    'ESDF_REQUIRE_MASK_APPLIED': ('esdf_require_mask_applied', _bool),
    'ESDF_MIN_PERSISTENCE_GENERATIONS': ('esdf_min_persistence_generations', int),
    'ESDF_STALE_TIMEOUT_SEC': ('esdf_stale_timeout_sec', float),
    'ESDF_INFLUENCE_DISTANCE': ('peg_esdf_influence_distance', float),
    'ESDF_MIN_DISTANCE': ('peg_esdf_min_distance', float),
    'ESDF_MESH_MAX_WITNESSES': ('esdf_mesh_max_witnesses', int),
    'ESDF_MESH_PRIORITY_WITNESSES_PER_LINK': ('esdf_mesh_priority_witnesses_per_link', int),
    'ESDF_MESH_VERTEX_BUDGET': ('esdf_mesh_vertex_budget', int),
    'ESDF_MESH_MAX_CACHE_AGE': ('esdf_mesh_max_cache_age', int),
    'ESDF_MESH_MAX_CACHE_AGE_STEPS': ('peg_esdf_max_cache_age_steps', int),
    'ESDF_EMPTY_CLEAR_SAMPLES': ('peg_esdf_empty_clear_samples', int),
}

# Contract keys holding link names, which get the robot TF prefix.
CONTRACT_LINK_LISTS = {
    'ESDF_COLLISION_EXCLUDED_LINKS': 'esdf_collision_excluded_links',
    'ESDF_MESH_HIGH_PRIORITY_LINKS': 'esdf_mesh_high_priority_links',
}

# Node parameters that a launch file can override, with their conversion from
# the launch argument string.
OVERRIDE_PARAMETERS: dict[str, Callable[[Any], Any]] = {
    'robot_urdf': str,
    'method': str,
    'rate': int,
    'output_rate': float,
    'cmd_timeout': float,
    'input_mode': str,
    'joint_velocity_processing_mode': str,
    'joint_state_topic': str,
    'twist_input_topic': str,
    'joint_velocity_input_topic': str,
    'joint_vel_output_topic': str,
    'state_topic': str,
    'activate_srv_name': str,
    'base_frame': str,
    'ee_frame': str,
    'enable_self_collision': _bool,
    'enable_env_collision': _bool,
    'enable_esdf_subscription': _bool,
    'esdf_volume_topic': str,
    'esdf_frame_id': str,
    'esdf_min_persistence_generations': int,
    'cpu_affinity': str,
    'peg_joint_upper_limit_caps': _float_csv,
    'background_cpu_affinity': str,
}


def overrides(values: dict[str, str]) -> dict[str, Any]:
    """Convert the non-empty launch argument values of OVERRIDE_PARAMETERS."""
    return {
        name: OVERRIDE_PARAMETERS[name](value.strip())
        for name, value in values.items() if name in OVERRIDE_PARAMETERS and value.strip()
    }


def node_name(robot_id: str, group_name: str) -> str:
    """Return the IK node name of a joint group."""
    return f'{robot_id}_{group_name}_peg'


def ik_groups(robot_groups: dict[str, Any]) -> dict[str, Any]:
    """Return the joint groups that define a kinematic chain for the IK."""
    return {
        name: group for name, group in robot_groups.items()
        if 'base_link' in group and 'end_effector_link' in group
    }


def ik_urdf_path(configured: str, package_share: str, robot_type: str) -> str:
    """Return the IK URDF of a joint group.

    Args:
        configured: The rendered robot_urdf of the group: an absolute path, a
            file name in the urdf/ directory of the robot package, or ''.
        package_share: Share directory of the robot package.
        robot_type: Robot type, which names the default <robot_type>_sim.urdf.
    """
    if configured and os.path.isabs(configured):
        return configured
    return os.path.join(package_share, 'urdf', configured or f'{robot_type}_sim.urdf')


def disabled_collision_pairs(params: dict[str, Any], prefix: Callable[[str], str]) -> list:
    """Return the disabled self-collision pairs, with the robot prefix applied.

    A non-empty OVERRIDE_ROBOT_DISABLED_COLLISIONS replaces
    ADDITIONAL_ROBOT_DISABLE_COLLISIONS, as in the simulation.
    """
    pairs = (params.get('OVERRIDE_ROBOT_DISABLED_COLLISIONS')
             or params.get('ADDITIONAL_ROBOT_DISABLE_COLLISIONS') or [])
    return [[prefix(link_a), prefix(link_b)] for link_a, link_b in pairs]


def node_parameters(params: dict[str, Any], group_name: str, group: dict[str, Any], *,
                    robot_id: str, prefix: Callable[[str], str], robot_urdf: str,
                    name: str = '') -> dict:
    """Return the node parameters of one joint group.

    Args:
        params: The params block of the robot contract.
        group_name: Joint group name, a key of ROBOT_JOINT_GROUPS.
        group: The joint group entry of the contract.
        robot_id: Robot identifier, used as the namespace of the topics.
        prefix: Function that applies the robot TF prefix to a link or joint name.
        robot_urdf: URDF file the IK uses.
        name: Node name, node_name(robot_id, group_name) when empty.

    Returns:
        The parameters, typed for the node.
    """
    parameters = dict(STACK_DEFAULTS)
    parameters.update({
        name: convert(params[key])
        for key, (name, convert) in CONTRACT_PARAMETERS.items() if key in params
    })
    if 'output_rate' not in parameters and 'rate' in parameters:
        parameters['output_rate'] = float(parameters['rate'])
    parameters.update({
        name: [prefix(link) for link in params[key]]
        for key, name in CONTRACT_LINK_LISTS.items() if params.get(key)
    })
    namespace = f'/{robot_id}'
    parameters.update({
        'robot_urdf': robot_urdf,
        'base_frame': prefix(group['base_link']),
        'ee_frame': prefix(group['end_effector_link']),
        'disabled_collision_pairs': json.dumps(disabled_collision_pairs(params, prefix)),
        'enable_self_collision': True,
        'enable_env_collision': True,
        # The public joint state topic includes the joints outside the group.
        'joint_state_topic': f'{namespace}/joint_states',
        'twist_input_topic': f'{namespace}/{group_name}/twist_cmd',
        'joint_velocity_input_topic': f'{namespace}/{group_name}/joint_velocity_cmd',
        'joint_vel_output_topic':
            f'{namespace}/{group_name}_forward_velocity_controller/commands',
        'state_topic': f'{namespace}/{group_name}_ik_state',
        'activate_srv_name': f'{namespace}/controller_manager/{group_name}_ik_enable',
        'esdf_enable_service': f'{namespace}/{group_name}_ik_esdf_enable',
        'debug_marker_topic': f'/{name or node_name(robot_id, group_name)}/debug/marker_array',
    })
    return parameters


def write_parameters_file(name: str, parameters: dict[str, Any]) -> str:
    """Write the parameters of a node to a temporary YAML file and return its path."""
    with tempfile.NamedTemporaryFile(
            'w', prefix=f'{name}_', suffix='.yaml', delete=False, encoding='utf-8') as output:
        yaml.safe_dump({'/**': {'ros__parameters': parameters}}, output, sort_keys=False)
    return output.name


def include_node(name: str, parameters_file: str, use_sim_time: bool) -> IncludeLaunchDescription:
    """Return the action that starts the IK node with its parameters file.

    The other arguments of the launch file are set empty, so that the launch
    configurations of the including launch do not leak into it and the
    parameters file stays the only source of the node parameters.
    """
    arguments = dict.fromkeys(LAUNCH_FILE_PARAMETER_ARGUMENTS, '')
    arguments.update({
        'name': name,
        'namespace': '',
        'params_file': parameters_file,
        'use_sim_time': str(use_sim_time).lower(),
        'collision_constraints_file': '',
    })
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory(PACKAGE), 'launch', LAUNCH_FILE)),
        launch_arguments=arguments.items(),
    )


def load_parameters_file(path: str) -> dict[str, Any]:
    """Return the ros__parameters of every node entry of a YAML parameters file."""
    if not os.path.isfile(path):
        raise FileNotFoundError(f'IK parameters file not found: {path}')
    with open(path, encoding='utf-8') as source:
        document = yaml.safe_load(source) or {}
    parameters = {}
    for entry in document.values():
        parameters.update((entry or {}).get('ros__parameters', {}))
    return parameters
