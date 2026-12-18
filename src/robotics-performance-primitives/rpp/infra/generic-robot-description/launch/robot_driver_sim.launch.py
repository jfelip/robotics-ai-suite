# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Starts the simulated robot driver: physics engine, scene bodies and sensor bridges."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

import os
import re
from ament_index_python.packages import \
    get_package_share_directory as FindPackageShare
from psv_core.scene_config import load_scene_config


def substitute_yaml_variables(config: dict) -> dict:
    """
    Recursively substitute ${variable_name} patterns in YAML config.

    Variables are resolved from the top-level keys in the config dictionary.
    For example, if config has 'robot_name: "ca01"', then '${robot_name}'
    will be replaced with 'ca01' throughout the config.

    Args:
        config: The parsed YAML configuration dictionary

    Returns:
        Config dictionary with all ${variable} patterns substituted
    """
    if not isinstance(config, dict):
        return config

    # Collect top-level variables (non-dict, non-list values)
    variables = {}
    for key, value in config.items():
        if isinstance(value, (str, int, float, bool)):
            variables[key] = str(value)

    def substitute_value(value):
        """Recursively substitute variables in a value."""
        if isinstance(value, str):
            # Replace ${var_name} patterns with their values
            def replace_var(match):
                var_name = match.group(1)
                return variables.get(var_name, match.group(0))
            return re.sub(r'\$\{(\w+)\}', replace_var, value)
        elif isinstance(value, dict):
            return {k: substitute_value(v) for k, v in value.items()}
        elif isinstance(value, list):
            return [substitute_value(item) for item in value]
        else:
            return value

    return substitute_value(config)


def config_has_camera_sensors(config_file: str) -> bool:
    """
    Check if the simulation config file contains any camera sensors.

    Parses the YAML config and looks for sensors with type='camera'
    under any body definition. Supports ${variable} substitution
    from top-level config keys (e.g., robot_name).

    Args:
        config_file: Path to the simulation scene YAML file

    Returns:
        True if at least one camera sensor is found, False otherwise
    """
    if not os.path.exists(config_file):
        print(f"--| Warning: Config file not found: {config_file}")
        return False

    try:
        config = load_scene_config(config_file)
        if not config or 'bodies' not in config:
            return False

        for body in config.get('bodies', []):
            sensors = body.get('sensors', [])
            for sensor in sensors:
                sensor_type = sensor.get('type', '')
                if sensor_type == 'camera':
                    print(
                        f"--| Found camera sensor: {sensor.get('name', 'unnamed')} "
                        f"on body: {body.get('name', 'unnamed')}"
                    )
                    return True

        return False

    except Exception as e:
        print(f"--| Warning: Error parsing config file: {e}")
        return False


def gazebo_sensor_bridge_nodes(config_file: str, sim_prefix: str) -> list:
    """Create one-way Gazebo-to-ROS bridges for configured native sensors."""
    if not os.path.exists(config_file):
        raise RuntimeError(f"Gazebo sensor config does not exist: {config_file}")
    config = load_scene_config(config_file)

    nodes = []

    def add_bridge(node_suffix, gz_topic, ros_topic, ros_type, gz_type, frame_id):
        node_name = re.sub(r'[^A-Za-z0-9_]', '_', f'gazebo_{node_suffix}_bridge')
        parameters = {'use_sim_time': False}
        if frame_id:
            parameters['override_frame_id'] = frame_id
        nodes.append(Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name=node_name,
            output='screen',
            arguments=[f'{gz_topic}@{ros_type}[{gz_type}'],
            remappings=[(gz_topic, ros_topic)],
            parameters=[parameters],
        ))

    for body in config.get('bodies', []):
        body_name = body.get('name', '')
        frame_prefix = body.get(
            'frame_prefix',
            f'{body_name}_' if body.get('agent', False) else '',
        )
        for sensor in body.get('sensors', []):
            sensor_name = sensor.get('name', '')
            sensor_type = sensor.get('type', '')
            frame_id = sensor.get('frame_id', '')
            if not body_name or not sensor_name or not frame_id:
                raise RuntimeError(
                    f"Gazebo sensor requires body name, sensor name, and frame_id: {sensor}"
                )
            if frame_prefix and not frame_id.startswith(frame_prefix):
                frame_id = f'{frame_prefix}{frame_id}'
            gz_base = f'/rpp/sensors/{body_name}/{sensor_name}'
            node_base = f'{body_name}_{sensor_name}'
            if sensor_type == 'camera':
                add_bridge(
                    f'{node_base}_color', f'{gz_base}/image',
                    f'/{sensor_name}/color/image_raw', 'sensor_msgs/msg/Image',
                    'gz.msgs.Image', frame_id,
                )
                add_bridge(
                    f'{node_base}_depth', f'{gz_base}/depth_image',
                    f'/{sensor_name}/depth/image_raw', 'sensor_msgs/msg/Image',
                    'gz.msgs.Image', frame_id,
                )
                add_bridge(
                    f'{node_base}_color_info', f'{gz_base}/camera_info',
                    f'/{sensor_name}/color/camera_info', 'sensor_msgs/msg/CameraInfo',
                    'gz.msgs.CameraInfo', frame_id,
                )
                add_bridge(
                    f'{node_base}_depth_info', f'{gz_base}/camera_info',
                    f'/{sensor_name}/depth/camera_info', 'sensor_msgs/msg/CameraInfo',
                    'gz.msgs.CameraInfo', frame_id,
                )
            elif sensor_type == 'lidar':
                add_bridge(
                    f'{node_base}_scan', gz_base, f'/{sensor_name}/scan',
                    'sensor_msgs/msg/LaserScan', 'gz.msgs.LaserScan', frame_id,
                )
            elif sensor_type == '6d_force_torque':
                prefix = f'/{sim_prefix}' if sim_prefix else ''
                add_bridge(
                    f'{node_base}_wrench', gz_base,
                    f'{prefix}/{body_name}/{sensor_name}/wrench',
                    'geometry_msgs/msg/WrenchStamped', 'gz.msgs.Wrench', frame_id,
                )
            else:
                raise RuntimeError(
                    f"Gazebo sensor type '{sensor_type}' is not supported for {node_base}"
                )
    return nodes


def launch_setup(ctx):
    """Includes the physics engine, the scene and the render engine of a simulation.

    Args:
        ctx: The launch context used to read the launch arguments.

    Returns:
        The actions that start the simulation.
    """
    sim_prefix = LaunchConfiguration('sim_prefix').perform(ctx)
    sim_config = LaunchConfiguration('sim_config').perform(ctx)
    this_package = LaunchConfiguration('robot_package').perform(ctx)
    timestep = LaunchConfiguration('timestep').perform(ctx)
    body_state_rate = LaunchConfiguration('body_state_rate').perform(ctx)
    spin_calls_per_step = LaunchConfiguration('spin_calls_per_step').perform(ctx)
    n_substeps = LaunchConfiguration('n_substeps').perform(ctx)
    engine = LaunchConfiguration('engine').perform(ctx)
    show_gui = LaunchConfiguration('show_gui').perform(ctx)
    debug_gui = LaunchConfiguration('debug_gui').perform(ctx)
    paused = LaunchConfiguration('paused').perform(ctx)

    # Render engine parameters
    render_backend = LaunchConfiguration('render_backend').perform(ctx)
    render_mode = LaunchConfiguration('render_mode').perform(ctx)
    render_rate = LaunchConfiguration('render_rate').perform(ctx)
    render_image_transport = LaunchConfiguration('render_image_transport').perform(ctx)
    render_color_transport = LaunchConfiguration('render_color_transport').perform(ctx)
    render_depth_transport = LaunchConfiguration('render_depth_transport').perform(ctx)
    render_depth_format = LaunchConfiguration('render_depth_format').perform(ctx)
    enable_render_engine = LaunchConfiguration('enable_render_engine').perform(ctx)

    config_file = os.path.join(FindPackageShare(this_package), "config", sim_config)

    print("--| Robot will be simulated")
    print(f"----| Timestep: {timestep}")
    print(f"----| Substeps: {n_substeps}")
    print(f"----| Engine: {engine}")
    print(f"----| Config: {config_file}")
    print(f"----| Viewer (render engine): {show_gui}")
    print(f"----| Physics debug window: {debug_gui}")
    print(f"----| Paused: {paused}")

    # Start simulated world
    sim_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(FindPackageShare('physics_sim'), 'launch',
                         'ros_physics_engine.launch.py')),
        launch_arguments={"sim_prefix": sim_prefix,
                          "paused": paused,
                          "gui": debug_gui,
                          "timestep": timestep,
                          "body_state_rate": body_state_rate,
                          "spin_calls_per_step": spin_calls_per_step,
                          "n_substeps": n_substeps,
                          "physics_engine": engine,
                          "sim_config_file": config_file}.items()
    )

    # ros_physics_engine.launch.py loads the scene with its body spawner; no second one here.
    nodes_to_start = [sim_include]

    # The render engine renders the camera sensors and owns the viewer window.
    has_cameras = config_has_camera_sensors(config_file)
    wants_viewer = show_gui.lower() == 'true'
    start_render_engine = (enable_render_engine.lower() == 'auto'
                           and (has_cameras or wants_viewer)) or \
                          (enable_render_engine.lower() == 'true')

    if engine == 'gazebo':
        sensor_bridges = gazebo_sensor_bridge_nodes(config_file, sim_prefix)
        nodes_to_start.extend(sensor_bridges)
        print(f"--| Starting {len(sensor_bridges)} native Gazebo sensor bridges")
    elif start_render_engine:
        print("--| Starting render engine for camera simulation and the viewer")
        print(f"----| Render Backend: {render_backend}")
        print(f"----| Render Mode: {render_mode}")
        print(f"----| Render Rate: {render_rate} Hz")

        render_engine_include = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(FindPackageShare('physics_sim_view'), 'launch',
                             'render_engine.launch.py')),
            launch_arguments={
                "backend": render_backend,
                "config_file": config_file,
                "simulation_state_topic": f"/{sim_prefix}/simulation_state".replace("//", "/"),
                "render_mode": render_mode,
                "render_rate": render_rate,
                "image_transport": render_image_transport,
                "color_transport": render_color_transport,
                "depth_transport": render_depth_transport,
                "depth_format": render_depth_format,
                "show_gui": show_gui,
                "use_sim_time": "true",
            }.items()
        )
        nodes_to_start.append(render_engine_include)
    elif has_cameras:
        print("--| Camera sensors detected but render engine is disabled")
    else:
        print("--| No camera sensors detected, skipping render engine")

    return nodes_to_start


def generate_launch_description():
    """Declare the simulation arguments and the setup function of this launch file."""
    ######################################
    # Launch arguments - Physics Simulation
    ######################################
    prefix_arg = DeclareLaunchArgument(
        "sim_prefix",
        default_value="pybullet",
        description="Prefix for simulation topics and services"
    )
    sim_config_file_arg = DeclareLaunchArgument(
        "sim_config",
        default_value="default_sim_scene.yaml",
        description="Simulation scene configuration file name (in robot_package/config/)"
    )
    robot_package_arg = DeclareLaunchArgument(
        "robot_package",
        default_value="generic_robot_description",
        description="Package containing the robot description and simulation config"
    )
    timestep_arg = DeclareLaunchArgument(
        "timestep",
        default_value="0.004166666666666667",
        description="Physics simulation timestep in seconds"
    )
    body_state_rate_arg = DeclareLaunchArgument(
        "body_state_rate",
        default_value="250.0",
        description="Publish rate of each body pose and TF in Hz; lower rates leave more of each physics step for the physics"
    )
    spin_calls_per_step_arg = DeclareLaunchArgument(
        "spin_calls_per_step",
        default_value="3",
        description="ROS callbacks processed per physics step"
    )
    n_substeps_arg = DeclareLaunchArgument(
        "n_substeps",
        default_value="1",
        description="Number of physics substeps per simulation step"
    )
    engine_arg = DeclareLaunchArgument(
        "engine",
        default_value="pybullet",
        description=(
            "Physics engine to use: 'pybullet', 'genesis', 'maniskill', "
            "'mujoco', or 'gazebo'"
        )
    )
    show_gui_arg = DeclareLaunchArgument(
        "show_gui",
        default_value="true",
        description=("Open the render-engine viewer window (SAPIEN backend): orbit camera, "
                     "Ctrl+drag forces, contacts and collision meshes")
    )
    debug_gui_arg = DeclareLaunchArgument(
        "debug_gui",
        default_value="false",
        description="Open the physics engine's own debug window (PyBullet GUI)"
    )
    paused_arg = DeclareLaunchArgument(
        "paused",
        default_value="false",
        description="Start simulation in paused state"
    )

    ######################################
    # Launch arguments - Render Engine (for camera sensors)
    ######################################
    enable_render_engine_arg = DeclareLaunchArgument(
        "enable_render_engine",
        default_value="auto",
        description=("Enable render engine for camera simulation: 'auto' (detect from "
                     "config), 'true', or 'false'")
    )
    render_backend_arg = DeclareLaunchArgument(
        "render_backend",
        default_value="auto",
        description=("Render backend: 'auto' (sapien when a hardware Vulkan GPU is present, "
                     "else pyrender), 'pyrender' (fast, offscreen) or 'sapien' "
                     "(Vulkan rasterizer with PBR and shadows)")
    )
    render_mode_arg = DeclareLaunchArgument(
        "render_mode",
        default_value="async",
        description="Render mode: 'sync' (render on state update) or 'async' (fixed rate)"
    )
    render_image_transport_arg = DeclareLaunchArgument(
        "render_image_transport",
        default_value="rclpy",
        description=("Camera image publisher: 'rclpy' or 'native' (rpp_render_publisher through "
                     "image_transport)"),
    )
    render_color_transport_arg = DeclareLaunchArgument(
        "render_color_transport",
        default_value="raw",
        description="Color stream plugin for native sink: 'raw' or 'compressed'",
    )
    render_depth_transport_arg = DeclareLaunchArgument(
        "render_depth_transport",
        default_value="raw",
        description="Depth stream plugin for native sink: 'raw' or 'compressedDepth'",
    )
    render_depth_format_arg = DeclareLaunchArgument(
        "render_depth_format",
        default_value="rvl",
        description="Codec for compressedDepth plugin: 'rvl' (default) or 'png'",
    )
    render_rate_arg = DeclareLaunchArgument(
        "render_rate",
        default_value="30.0",
        description="Render rate in Hz for async mode"
    )
    ######################################

    opfunc = OpaqueFunction(function=launch_setup)
    ld = LaunchDescription([
        # Physics simulation arguments
        prefix_arg,
        sim_config_file_arg,
        robot_package_arg,
        timestep_arg,
        body_state_rate_arg,
        spin_calls_per_step_arg,
        n_substeps_arg,
        engine_arg,
        show_gui_arg,
        debug_gui_arg,
        paused_arg,
        # Render engine arguments
        enable_render_engine_arg,
        render_backend_arg,
        render_mode_arg,
        render_rate_arg,
        render_image_transport_arg,
        render_color_transport_arg,
        render_depth_transport_arg,
        render_depth_format_arg,
    ])
    ld.add_action(opfunc)
    return ld
