# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Robot interface launch file: simulation or real hardware driver, and robot_state_publisher.

In simulation it starts the physics engine with the scene, the simulated robot
driver, the static collider source of the IK groups, and robot_state_publisher.
On a real robot it starts the robot driver only. The controllers are started by
robot_control.launch.py, or by the robot driver when it owns ros2_control.

This file can be launched on its own or included by robot_stack.launch.py.

Launch arguments:
    robot_config_pkg: Package containing the robot configuration.
    robot_config_file: Configuration file name in the config/ directory.
    tf_prefix: Robot TF prefix override.
    is_simulation: True for simulation, False for the real robot.
    show_gui: Open the simulation viewer (render engine window).
    debug_gui: Open the physics engine's own debug window.
    use_fake_hardware: Use fake hardware in the real driver.
    sim_config: Scene config overriding SIMULATION.config.
    sim_prefix: Simulation transport prefix override.
    sim_engine: Physics engine overriding SIMULATION.engine.
    robot_description_content: Pre-generated URDF content, optional.
    robot_description_xacro: Path to the robot xacro file, optional.
"""

import importlib.util
import json
import os
from pathlib import Path
import subprocess
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_directory as FindPackageShare
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

SIMULATION_STATE_FIELDS = {
    'excluded_objects': [''],
    'static_objects': [''],
    'default_collision_radius': 0.05,
    'service_timeout': 2.0,
}


def _load_helper(file_name: str):
    """Load a helper module from the include/ directory of this package."""
    helper_path = os.path.join(os.path.dirname(__file__), 'include', file_name)
    spec = importlib.util.spec_from_file_location(
        f'generic_robot_description_{file_name[:-3]}', helper_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


contract_config = _load_helper('contract_config.py')
peg_config = _load_helper('intel_peg_config.py')


def _launch_arg(ctx, name: str) -> str:
    """Return the performed value of a launch argument."""
    return LaunchConfiguration(name).perform(ctx)


def _is_true(value: str) -> bool:
    """Return whether a launch argument string represents a truthy boolean."""
    return value.strip().lower() in ('true', '1', 'yes', 'on')


def _xacro_command(contract, runtime, arg_context, mode, xacro: str, sim_prefix: str,
                   link_prefix: str = '') -> list:
    """Build the xacro command that renders the robot description."""
    command = [
        'xacro ',
        xacro,
        f" robot_name:={runtime['robot_id']}",
    ]
    if link_prefix:
        command.append(f' prefix:={link_prefix}')
    if sim_prefix:
        command.append(f' sim_prefix:={sim_prefix}')
    is_simulation = str(runtime['is_simulation']).lower()
    command.extend([
        f' is_simulation:={is_simulation}',
        f" ros2_control_real:={str(runtime['enable_real_robot_control']).lower()}",
        f' generate_ros2_control_tag:={is_simulation}',
    ])
    if runtime['enable_real_robot_control']:
        command.append(f" use_fake_hardware:={str(runtime['use_fake_hardware']).lower()}")
    local_context = dict(arg_context)
    if link_prefix:
        local_context['tf_prefix'] = link_prefix
    contract_config.append_xacro_args(
        command, contract_config.description_xacro_args(contract, mode, local_context))
    return command


def _simulation_scene_path(package: str, scene: str) -> str:
    """Return the absolute path of the simulation scene, or '' when unset."""
    if scene and os.path.isabs(scene):
        return scene
    if scene:
        return os.path.join(FindPackageShare(package), 'config', scene)
    return ''


def _simulation_driver_include(contract, arg_context, sim_driver: dict, runtime: dict,
                               sim_prefix: str, robot_description_xacro: str):
    """Return the include action of the simulated robot driver."""
    driver_args = {
        'tf_prefix': runtime['tf_prefix'],
        'robot_description_file': robot_description_xacro,
        'robot_ns': runtime['robot_id'],
        'sim_prefix': sim_prefix,
        'start_control_manager': LaunchConfiguration('sim_start_control_manager'),
        'start_controllers': LaunchConfiguration('sim_start_controllers'),
        'start_robot_state_publisher': LaunchConfiguration(
            'sim_driver_start_robot_state_publisher'),
    }
    driver_args.update(contract_config.driver_launch_args(contract, 'simulation', arg_context))
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            FindPackageShare(sim_driver['package']), 'launch', sim_driver['launch_file'])),
        launch_arguments=driver_args.items(),
    )


def _load_env_to_colliders_helper():
    """Load pure-Python geometry helpers from scripts/env_to_colliders_node.py."""
    script_path = (
        Path(FindPackageShare('generic_robot_description')).parents[1]
        / 'lib' / 'generic_robot_description' / 'env_to_colliders_node.py'
    )
    if not script_path.is_file():
        script_path = Path(__file__).resolve().parents[1] / 'scripts' / 'env_to_colliders_node.py'
    spec = importlib.util.spec_from_file_location('generic_robot_env_colliders', script_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _scene_robot_pose(scene_file: str, robot_id: str):
    """Extract an agent's (pos, rot_xyzw) from an Environment manifest or scene YAML."""
    helper = _load_env_to_colliders_helper()
    try:
        scene_path = helper.resolve_resource_path(scene_file)
        return helper.resolve_robot_spawn_pose(scene_path, robot_name=robot_id)
    except Exception:
        return helper.ZERO_POS, helper.IDENTITY_QUAT_XYZW


def _group_base_poses(
    contract: dict,
    runtime: dict,
    arg_context: dict,
    mode: str,
    xacro_path: str,
    sim_prefix: str,
    robot_com_pos,
    robot_com_rot,
) -> dict:
    """Compute world->group_base pose for each IK group in the robot URDF."""
    helper = _load_env_to_colliders_helper()
    cmd = [
        'xacro', xacro_path,
        f"robot_name:={runtime['robot_id']}",
    ]
    if runtime['tf_prefix']:
        cmd.append(f"prefix:={runtime['tf_prefix']}")
    if sim_prefix:
        cmd.append(f'sim_prefix:={sim_prefix}')
    is_sim = str(runtime['is_simulation']).lower()
    cmd.extend([
        f'is_simulation:={is_sim}',
        f"ros2_control_real:={str(runtime['enable_real_robot_control']).lower()}",
        f'generate_ros2_control_tag:={is_sim}',
    ])
    for key, value in contract_config.description_xacro_args(
        contract, mode, arg_context
    ).items():
        cmd.append(f'{key}:={value}')
    try:
        urdf_xml = subprocess.check_output(cmd, text=True)
        root_elem = ET.fromstring(urdf_xml)  # nosec B314
        _, poses = helper._extract_urdf_link_poses(root_elem, robot_com_pos, robot_com_rot)
        return poses
    except Exception:
        return {}


def _env_collider_nodes(
    config_params: dict,
    contract: dict,
    runtime: dict,
    arg_context: dict,
    mode: str,
    xacro_path: str,
    sim_prefix: str,
    cell_or_scene_file: str,
    use_sim_time: bool,
    body_z_offsets: dict | None = None,
) -> list:
    """Return one env_to_colliders node per IK group with exact group base-frame poses."""
    groups = peg_config.ik_groups(config_params.get('ROBOT_JOINT_GROUPS', {}) or {})
    if not groups or not cell_or_scene_file:
        print('--| Skipping static collider source (no IK groups or scene/cell config)')
        return []
    robot_id = runtime['robot_id']
    tf_prefix = runtime['tf_prefix']
    robot_com_pos, robot_com_rot = _scene_robot_pose(cell_or_scene_file, robot_id)
    link_poses = _group_base_poses(
        contract, runtime, arg_context, mode, xacro_path, sim_prefix,
        robot_com_pos, robot_com_rot,
    )
    offsets_json = json.dumps(body_z_offsets or {})
    nodes = []
    for group_name, group in groups.items():
        ik_node = peg_config.node_name(robot_id, group_name)
        group_base = contract_config.prefix_link_name(group['base_link'], tf_prefix)
        base_pos, base_rot = link_poses.get(group_base, (robot_com_pos, robot_com_rot))
        print(f'--| Starting env_to_colliders source for /{ik_node} (base={group_base})')
        print(f'----| Cell/scene config: {cell_or_scene_file}')
        nodes.append(Node(
            package='generic_robot_description',
            executable='env_to_colliders_node.py',
            name=f'{robot_id}_{group_name}_env_colliders',
            output='screen',
            parameters=[{
                'env_or_cell_config': cell_or_scene_file,
                'target_services': [f'/{ik_node}'],
                'robot_pos': [float(v) for v in base_pos],
                'robot_rot': [float(v) for v in base_rot],
                'body_z_offsets_json': ParameterValue(offsets_json, value_type=str),
                'use_sim_time': use_sim_time,
            }],
        ))
    return nodes


def _simulation_nodes(ctx, contract, config_params, arg_context, simulation: dict,
                      runtime: dict, sim_prefix: str, sim_engine: str, scene_file: str,
                      robot_description_xacro: str):
    """Return the physics engine, driver and collider actions, or None on error."""
    sim_driver = contract_config.driver_config(contract, 'simulation')
    if not sim_driver['package'] or not sim_driver['launch_file']:
        print('ERROR: Simulation robot configuration missing hardware interface launch file.')
        return None
    print(f'--| Starting simulation engine ({sim_engine})')
    actions = [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            FindPackageShare('generic_robot_description'), 'launch',
            'robot_driver_sim.launch.py')),
        launch_arguments={
            'sim_prefix': sim_prefix,
            'robot_package': contract['package'],
            'timestep': str(simulation['timestep']),
            'n_substeps': str(simulation['substeps']),
            'engine': sim_engine,
            'show_gui': runtime['show_gui'],
            'debug_gui': runtime['debug_gui'],
            'paused': simulation['paused'],
            'sim_config': simulation['config'],
            'render_image_transport': _launch_arg(ctx, 'render_image_transport'),
            'render_color_transport': _launch_arg(ctx, 'render_color_transport'),
            'render_depth_transport': _launch_arg(ctx, 'render_depth_transport'),
            'render_depth_format': _launch_arg(ctx, 'render_depth_format'),
        }.items(),
    )]
    print(f"--| Loading simulated hardware driver: {sim_driver['launch_file']}")
    actions.append(_simulation_driver_include(
        contract, arg_context, sim_driver, runtime, sim_prefix, robot_description_xacro))
    if _is_true(_launch_arg(ctx, 'start_sim_colliders')):
        actions.extend(_env_collider_nodes(
            config_params, contract, runtime, arg_context, 'simulation',
            robot_description_xacro, sim_prefix, scene_file, use_sim_time=True,
        ))
    return actions


def _real_nodes(ctx, contract, config_params, arg_context, runtime: dict,
                robot_description_xacro: str):
    """Return the real hardware driver include and optional real-hardware Cell colliders."""
    real_driver = contract_config.driver_config(contract, 'real')
    if not real_driver['package'] or not real_driver['launch_file']:
        print('ERROR: Real robot configuration missing hardware interface launch file.')
        return None
    print(f"--| Loading real hardware driver: {real_driver['launch_file']}")
    cpu_affinity = _launch_arg(ctx, 'ros2_control_cpu_affinity')
    driver_args = {
        'tf_prefix': runtime['tf_prefix'],
        'robot_description_file': robot_description_xacro,
        'robot_ns': runtime['robot_id'],
        'use_fake_hardware': str(runtime['use_fake_hardware']).lower(),
        'ros2_control_cpu_affinity': cpu_affinity,
    }
    driver_args.update(contract_config.driver_launch_args(contract, 'real', arg_context))
    # A launch argument given on the command line overrides the robot config value.
    if cpu_affinity:
        driver_args['ros2_control_cpu_affinity'] = cpu_affinity
    actions = [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            FindPackageShare(real_driver['package']), 'launch', real_driver['launch_file'])),
        launch_arguments=driver_args.items(),
    )]
    cell_cfg = config_params.get('CELL') or {}
    cell_scene = _launch_arg(ctx, 'cell_scene').strip() or str(cell_cfg.get('scene', '')).strip()
    if cell_scene and _is_true(_launch_arg(ctx, 'start_env_colliders')):
        real_offsets = cell_cfg.get('real_body_z_offsets') or {}
        actions.extend(_env_collider_nodes(
            config_params, contract, runtime, arg_context, 'real',
            robot_description_xacro, '', cell_scene, use_sim_time=False,
            body_z_offsets=real_offsets,
        ))
    return actions


def _robot_state_publisher(config_params: dict, runtime: dict, robot_description) -> Node:
    """Return the robot_state_publisher node of a simulated robot."""
    robot_id = runtime['robot_id']
    print('--| Starting robot state publisher')
    return Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace=robot_id,
        name='robot_state_publisher',
        output='both',
        parameters=[{
            'robot_description': ParameterValue(robot_description, value_type=str),
            'publish_frequency': float(config_params['ROBOT_STATE_PUB_FREQ']),
            'use_sim_time': runtime['is_simulation'],
        }],
        remappings=[
            ('/joint_states', f'/{robot_id}/joint_states'),
            ('/robot_description', ['/', robot_id, '/robot_description_unprefixed']),
        ],
    )


def launch_setup(ctx):
    """Build the interface nodes and includes of the robot.

    Args:
        ctx: The launch context used to read the launch arguments.

    Returns:
        The actions to start, or an empty list when the configuration is incomplete.
    """
    nodes_to_start = []
    try:
        contract = contract_config.load_contract(
            _launch_arg(ctx, 'robot_config_pkg'), _launch_arg(ctx, 'robot_config_file'))
    except FileNotFoundError as error:
        print(f'ERROR: {error}')
        return []

    config_params = contract['params']
    runtime = contract_config.resolve_runtime(contract, {
        'tf_prefix': _launch_arg(ctx, 'tf_prefix'),
        'is_simulation': _launch_arg(ctx, 'is_simulation'),
        'show_gui': _launch_arg(ctx, 'show_gui'),
        'debug_gui': _launch_arg(ctx, 'debug_gui'),
        'use_fake_hardware': _launch_arg(ctx, 'use_fake_hardware'),
        'start_control_controllers': _launch_arg(ctx, 'start_control_controllers'),
    })
    mode = 'real' if runtime['enable_real_robot_control'] else 'simulation'
    package = contract['package']
    simulation = contract_config.apply_sim_prefix(
        contract_config.simulation_config(contract, _launch_arg(ctx, 'sim_config')),
        _launch_arg(ctx, 'sim_prefix'))
    sim_prefix = simulation['prefix']
    sim_engine = _launch_arg(ctx, 'sim_engine') or simulation['engine']
    scene_file = _simulation_scene_path(package, simulation['config'])
    arg_context = contract_config.context_for_args(contract, runtime, simulation)
    force_regenerate = _launch_arg(ctx, 'force_regenerate')
    robot_description_xacro = (_launch_arg(ctx, 'robot_description_xacro')
                               or contract_config.description_xacro_path(contract))
    robot_description_content = _launch_arg(ctx, 'robot_description_content')

    print(f"\n=== Robot Interface for {runtime['robot_id']} ===")
    print('Mode: REAL ROBOT' if mode == 'real' else 'Mode: SIMULATION')

    # The URDF files of the simulation are generated before the simulation starts.
    nodes_to_start.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            FindPackageShare('generic_robot_description'), 'launch', 'include',
            'generate_robot_descriptions.launch.py')),
        launch_arguments={
            'robot_config_pkg': package,
            'robot_config_file': _launch_arg(ctx, 'robot_config_file'),
            'tf_prefix': runtime['tf_prefix'],
            'sim_prefix': sim_prefix,
            'is_simulation': str(runtime['is_simulation']),
            'use_fake_hardware': str(runtime['use_fake_hardware']).lower(),
            'force_regenerate': force_regenerate,
            'convert_urdf_python': LaunchConfiguration('convert_urdf_python'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('is_simulation')),
    ))

    if runtime['enable_real_robot_control']:
        route = _real_nodes(
            ctx, contract, config_params, arg_context, runtime, robot_description_xacro
        )
    else:
        route = _simulation_nodes(ctx, contract, config_params, arg_context, simulation,
                                  runtime, sim_prefix, sim_engine, scene_file,
                                  robot_description_xacro)
    if route is None:
        return []
    nodes_to_start.extend(route)

    if not runtime['enable_real_robot_control'] and _is_true(
            _launch_arg(ctx, 'start_robot_state_publisher')):
        robot_description = robot_description_content or Command(_xacro_command(
            contract, runtime, arg_context, mode, robot_description_xacro, sim_prefix,
            link_prefix=runtime['tf_prefix']))
        nodes_to_start.append(_robot_state_publisher(config_params, runtime, robot_description))

    print('=== Robot Interface setup complete ===\n')
    return nodes_to_start


def generate_launch_description():
    """Declare the arguments and the setup function of this launch file."""
    args = [
        DeclareLaunchArgument('robot_config_pkg',
                              description='Package containing robot configuration files'),
        DeclareLaunchArgument('robot_config_file', default_value='default_params.yaml',
                              description='Configuration file name (in config/ directory)'),
        DeclareLaunchArgument('tf_prefix', default_value='',
                              description='TF prefix for the robot (robot ID plus underscore)'),
        DeclareLaunchArgument('is_simulation', default_value='true',
                              description='True for simulation, False for real robot'),
        DeclareLaunchArgument('show_gui', default_value='',
                              description='Open the simulation viewer window'),
        DeclareLaunchArgument('debug_gui', default_value='',
                              description="Open the physics engine's debug window"),
        DeclareLaunchArgument('use_fake_hardware', default_value='',
                              description='Use fake hardware in the real robot driver'),
        DeclareLaunchArgument('start_control_controllers', default_value='false',
                              description='Start command controllers from the robot adapter'),
        DeclareLaunchArgument(
            'sim_start_control_manager', default_value='false',
            description=('Start ros2_control from the simulation driver; normally false because '
                         'robot_control.launch.py owns the control process')),
        DeclareLaunchArgument(
            'sim_start_controllers', default_value='false',
            description=('Spawn controllers from the simulation driver; normally false because '
                         'robot_control.launch.py owns controller startup')),
        DeclareLaunchArgument(
            'sim_driver_start_robot_state_publisher', default_value='false',
            description=("Start the robot-specific simulation driver's robot_state_publisher; "
                         'generic_robot_description owns it by default')),
        DeclareLaunchArgument(
            'start_robot_state_publisher', default_value='true',
            description='Start robot_state_publisher in simulation mode'),
        DeclareLaunchArgument(
            'start_sim_colliders', default_value='true',
            description='Start static environment collider bridge nodes in simulation'),
        DeclareLaunchArgument(
            'start_env_colliders', default_value='true',
            description='Start static Cell collider bridge nodes on real hardware'),
        DeclareLaunchArgument(
            'cell_scene', default_value='',
            description='Optional Cell scene YAML override for real-hardware env_to_colliders'),
        DeclareLaunchArgument('ros2_control_cpu_affinity', default_value='',
                              description='Optional taskset CPU list for real ros2_control'),
        DeclareLaunchArgument('force_regenerate', default_value='false',
                              description='Force regeneration of simulation URDF and collisions'),
        DeclareLaunchArgument('convert_urdf_python', default_value='python3',
                              description='Python interpreter used for URDF mesh conversion'),
        DeclareLaunchArgument('sim_config', default_value='',
                              description='Scene config YAML file (overrides SIMULATION.config)'),
        DeclareLaunchArgument(
            'sim_prefix', default_value='',
            description=('Simulation transport prefix; overrides SIMULATION.prefix, '
                         'which overrides physics_sim')),
        DeclareLaunchArgument('sim_engine', default_value='',
                              description='Physics engine override (pybullet, mujoco or gazebo)'),
        DeclareLaunchArgument('render_image_transport', default_value='rclpy',
                              description='Render engine image sink: rclpy or native'),
        DeclareLaunchArgument('render_color_transport', default_value='raw',
                              description='Native render sink color plugin: raw or compressed'),
        DeclareLaunchArgument(
            'render_depth_transport', default_value='raw',
            description='Native render sink depth plugin: raw or compressedDepth',
        ),
        DeclareLaunchArgument('render_depth_format', default_value='rvl',
                              description='Codec for compressedDepth: rvl (default) or png'),
        DeclareLaunchArgument('robot_description_content', default_value='',
                              description='Pre-generated robot description URDF (optional)'),
        DeclareLaunchArgument('robot_description_xacro', default_value='',
                              description='Path to robot description XACRO file (optional)'),
    ]
    env_actions = []
    ros_discovery_server = os.environ.get('ROS_DISCOVERY_SERVER', '')
    if ros_discovery_server:
        env_actions.append(SetEnvironmentVariable('ROS_DISCOVERY_SERVER', ros_discovery_server))
        print(f'[DDS] Using Discovery Server: {ros_discovery_server}')
    fastrtps_profiles = os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE', '')
    if fastrtps_profiles:
        env_actions.append(
            SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', fastrtps_profiles))

    ld = LaunchDescription(env_actions + args)
    ld.add_action(OpaqueFunction(function=launch_setup))
    return ld
