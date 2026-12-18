# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Generates the URDF files of a robot description package for simulation.

Included by robot_hw_interface.launch.py in simulation. It runs xacro to write
<ROBOT_TYPE>.urdf, converts that file into the simulation URDF, and maintains the
cache of disabled self-collision pairs that belongs to the simulation URDF.
"""

import hashlib
import importlib.util
import json
import os
import tempfile
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_prefix as FindPackage
from ament_index_python.packages import get_package_share_directory as FindPackageShare
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import Command, LaunchConfiguration


def _load_contract_config():
    """Load the shared contract helper module from this package."""
    helper_path = os.path.join(os.path.dirname(__file__), 'contract_config.py')
    spec = importlib.util.spec_from_file_location(
        'generic_robot_description_contract_config', helper_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


contract_config = _load_contract_config()


def _remove_if_exists(path: str, label: str) -> None:
    """Delete a generated file when present, reporting the removal."""
    if os.path.exists(path):
        os.remove(path)
        print(f'Deleted {label}: {path}')


def _xacro_command(contract, runtime, arg_context, mode, sim_prefix, urdf_output) -> list:
    """Build the xacro command line that writes the robot URDF."""
    is_simulation = str(runtime['is_simulation']).lower()
    command = [
        'xacro ',
        contract_config.description_xacro_path(contract),
        f" robot_name:={runtime['robot_id']}",
    ]
    if runtime['tf_prefix']:
        command.append(f" prefix:={runtime['tf_prefix']}")
    if sim_prefix:
        command.append(f' sim_prefix:={sim_prefix}')
    command.extend([
        f' is_simulation:={is_simulation}',
        f" ros2_control_real:={str(runtime['enable_real_robot_control']).lower()}",
        f' generate_ros2_control_tag:={is_simulation}',
    ])
    if runtime['enable_real_robot_control']:
        command.append(f" use_fake_hardware:={str(runtime['use_fake_hardware']).lower()}")
    contract_config.append_xacro_args(
        command, contract_config.description_xacro_args(contract, mode, arg_context))
    command.append(f' -o {urdf_output}')
    return command


def _collision_cache_file(sim_urdf: str) -> str:
    """Return the cache file for the disabled collision pairs of a URDF.

    The name is a hash of the URDF content, so a changed URDF gets a new cache.
    Without a URDF file the hash of its path is used.
    """
    if os.path.isfile(sim_urdf):
        with open(sim_urdf, 'rb') as urdf_stream:
            digest = hashlib.sha256(urdf_stream.read()).hexdigest()[:20]
    else:
        digest = hashlib.sha256(sim_urdf.encode()).hexdigest()[:20]
    cache_dir = os.path.join(tempfile.gettempdir(), 'pybullet_self_collision_cache')
    os.makedirs(cache_dir, exist_ok=True)
    return os.path.join(cache_dir, f'{digest}.json')


def _collision_overrides(config_params: dict, tf_prefix: str) -> list:
    """Return the disabled collision pairs configured for the robot.

    The override list replaces the additional list when it is not empty. The link
    names are prefixed like the robot links in the URDF.
    """
    override = config_params.get('OVERRIDE_ROBOT_DISABLED_COLLISIONS', []) or []
    additional = config_params.get('ADDITIONAL_ROBOT_DISABLE_COLLISIONS', []) or []
    return [[contract_config.prefix_link_name(a, tf_prefix),
             contract_config.prefix_link_name(b, tf_prefix)]
            for a, b in (override or additional)]


def _write_collision_cache(sim_urdf: str, pairs: list) -> None:
    """Write the configured disabled pairs where the simulation engine reads them.

    The file is rewritten on every launch. The engine computes its own pairs only
    when this file is missing, so the simulation uses the configured pairs only.
    """
    collision_file = _collision_cache_file(sim_urdf)
    with open(collision_file, 'w') as stream:
        json.dump(pairs, stream)
    print(f'Wrote {len(pairs)} disabled collision pairs to {collision_file}')


def _strip_world_root_from_urdf_file(urdf_path: str) -> None:
    """Remove any static 'world' link and its joints from a generated URDF file."""
    tree = ET.parse(urdf_path)  # nosec B314
    root = tree.getroot()
    world_links = [
        elem for elem in root.findall('link') if elem.attrib.get('name') == 'world'
    ]
    if not world_links:
        return
    for joint in list(root.findall('joint')):
        parent = joint.find('parent')
        if parent is not None and parent.attrib.get('link') == 'world':
            root.remove(joint)
    for link in world_links:
        root.remove(link)
    tree.write(urdf_path, encoding='utf-8', xml_declaration=True)


def launch_setup(ctx):
    """Generate the simulation URDF and the collision cache of a robot.

    Args:
        ctx: The launch context used to read the launch arguments.

    Returns:
        An empty list; the actions only generate files.
    """
    force_regenerate = LaunchConfiguration('force_regenerate').perform(ctx).lower() == 'true'
    convert_python = LaunchConfiguration('convert_urdf_python').perform(ctx)

    try:
        contract = contract_config.load_contract(
            LaunchConfiguration('robot_config_pkg').perform(ctx),
            LaunchConfiguration('robot_config_file').perform(ctx))
    except FileNotFoundError as error:
        print(f'ERROR: {error}')
        return []

    config_params = contract['params']
    runtime = contract_config.resolve_runtime(contract, {
        'robot_id': LaunchConfiguration('robot_id').perform(ctx),
        'tf_prefix': LaunchConfiguration('tf_prefix').perform(ctx),
        'is_simulation': LaunchConfiguration('is_simulation').perform(ctx),
        'use_fake_hardware': LaunchConfiguration('use_fake_hardware').perform(ctx),
    })
    simulation = contract_config.apply_sim_prefix(
        contract_config.simulation_config(contract),
        LaunchConfiguration('sim_prefix').perform(ctx))
    sim_prefix = simulation['prefix']
    arg_context = contract_config.context_for_args(contract, runtime, simulation)
    mode = 'real' if runtime['enable_real_robot_control'] else 'simulation'
    print(f"Generating robot descriptions for {contract['package']} ({mode})")

    if runtime['enable_real_robot_control']:
        real_driver = contract_config.driver_config(contract, 'real')
        if not real_driver['package'] or not real_driver['launch_file']:
            print('ERROR: Real robot configuration missing hardware interface launch file.')
            return []

    robot_type = contract_config.robot_type(contract)
    output_stem = LaunchConfiguration('output_stem').perform(ctx).strip() or robot_type
    package_share = FindPackageShare(contract['package'])
    urdf = os.path.join(package_share, 'urdf', output_stem + '.urdf')
    sim_urdf = os.path.join(package_share, 'urdf', output_stem + '_sim.urdf')
    if force_regenerate:
        print('Force regeneration enabled - clearing existing URDF files')
        _remove_if_exists(urdf, 'URDF')
        _remove_if_exists(sim_urdf, 'simulation URDF')

    strip_world_root = (
        LaunchConfiguration('strip_world_root').perform(ctx).lower() == 'true'
    )
    convert_script = os.path.join(
        FindPackage('generic_robot_description'), 'lib', 'generic_robot_description',
        'convert_urdf.py')
    xacro = Command(_xacro_command(contract, runtime, arg_context, mode, sim_prefix, urdf))
    convert = Command([f'{convert_python} {convert_script} {urdf} {sim_urdf}'])
    xacro.perform(ctx)
    if strip_world_root:
        _strip_world_root_from_urdf_file(urdf)
    print(f'Generated URDF for {robot_type} (robot_id={runtime["robot_id"]}) at {urdf}')
    convert.perform(ctx)
    print(f'Generated simulation URDF for {robot_type} at {sim_urdf}')

    _write_collision_cache(sim_urdf, _collision_overrides(config_params, runtime['tf_prefix']))
    return []


def generate_launch_description():
    """Declare the arguments and the setup function of this launch file."""
    config_pkg = DeclareLaunchArgument(
        'robot_config_pkg',
        description='Package containing robot configuration files'
    )
    config_file = DeclareLaunchArgument(
        'robot_config_file',
        default_value='default_params.yaml',
        description='Configuration file name (in config/ directory)'
    )
    tf_prefix = DeclareLaunchArgument(
        'tf_prefix',
        default_value='',
        description='TF prefix for the robot (robot ID with trailing underscore)'
    )
    sim_prefix = DeclareLaunchArgument(
        'sim_prefix',
        default_value='',
        description='Simulation transport prefix override'
    )
    is_simulation = DeclareLaunchArgument(
        'is_simulation',
        default_value='',
        description='True for simulation, False for real robot'
    )
    force_regenerate = DeclareLaunchArgument(
        'force_regenerate',
        default_value='false',
        description='Force regeneration of the simulation URDF files'
    )
    convert_urdf_python = DeclareLaunchArgument(
        'convert_urdf_python',
        default_value='python3',
        description='Python interpreter used for URDF mesh conversion'
    )
    robot_id_arg = DeclareLaunchArgument(
        'robot_id',
        default_value='',
        description='Optional robot instance ID override (defaults to contract ROBOT.id)'
    )
    output_stem_arg = DeclareLaunchArgument(
        'output_stem',
        default_value='',
        description='Optional output URDF filename stem (defaults to contract ROBOT_TYPE)'
    )
    strip_world_root_arg = DeclareLaunchArgument(
        'strip_world_root',
        default_value='false',
        description="Strip any static 'world' root link from the generated URDF"
    )
    use_fake_hardware = DeclareLaunchArgument(
        'use_fake_hardware',
        default_value='',
        description='Use fake hardware when generating real-robot URDF descriptions'
    )

    ld = LaunchDescription([
        config_pkg,
        config_file,
        robot_id_arg,
        output_stem_arg,
        strip_world_root_arg,
        tf_prefix,
        sim_prefix,
        is_simulation,
        use_fake_hardware,
        force_regenerate,
        convert_urdf_python,
    ])
    ld.add_action(OpaqueFunction(function=launch_setup))
    return ld
