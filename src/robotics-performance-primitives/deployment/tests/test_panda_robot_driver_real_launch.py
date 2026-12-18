# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Tests for the Panda UMI real-driver launch configuration.

The checks read the robot-panda-umi sources in place. Cases that load the launch or xacro
modules need the ROS 2 Python environment and are skipped without it.
"""

import importlib.util
from pathlib import Path

import pytest
import yaml

RPP = Path(__file__).parents[2] / 'rpp'
PANDA = RPP / 'robot-descriptions' / 'robot-panda-umi' / 'panda_umi_description'
ROS_ENVIRONMENT = (importlib.util.find_spec('ament_index_python') is not None
                   and importlib.util.find_spec('xacro') is not None)
needs_ros = pytest.mark.skipif(not ROS_ENVIRONMENT,
                               reason='needs the ROS 2 Python environment')


def _load_launch_module():
    path = PANDA / 'launch' / 'robot_driver_real.launch.py'
    spec = importlib.util.spec_from_file_location('robot_driver_real_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_simulation_driver_launches_topic_based_control_stack() -> None:
    """Keep Panda simulation on the generic topic-based hardware interface."""
    path = PANDA / 'launch' / 'robot_driver_sim.launch.py'
    source = path.read_text(encoding='utf-8')
    assert 'physics_sim/TopicBasedHardwareInterface' in (
        PANDA / 'urdf' / 'panda_umi.urdf.xacro'
    ).read_text(encoding='utf-8')
    assert "executable='ros2_control_node'" in source
    assert "'sim_prefix': sim_prefix" in source
    assert "sim_prefix_arg = DeclareLaunchArgument" in source
    assert "default_value='physics_sim'" in source
    assert "executable='robot_state_publisher'" in source
    assert "_controller_spawner(robot_ns, 'joint_state_broadcaster')" in source
    assert "_controller_spawner(robot_ns, 'fr3_ft_sensor_broadcaster')" in source
    assert "_controller_spawner(robot_ns, 'arm_forward_velocity_controller')" in source
    assert "_controller_spawner(robot_ns, 'gripper_forward_position_controller')" in source

    controller_manager = (
        PANDA / 'config' / 'controller_manager.yaml'
    ).read_text(encoding='utf-8')
    sensor_config = (
        PANDA / 'config' / 'sim_sensor_broadcaster.yaml'
    ).read_text(encoding='utf-8')
    assert 'force_torque_sensor_broadcaster/ForceTorqueSensorBroadcaster' in controller_manager
    assert 'sensor_name: $(var robot_ns)_fr3_tcp' in sensor_config


def test_simulator_uses_only_group_joint_state_topics() -> None:
    """Keep the public joint-state topic owned by ros2_control."""
    path = (
        RPP
        / 'experience'
        / 'physics-simulation'
        / 'physics_sim'
        / 'physics_sim_py'
        / 'PhysicsSimulation.py'
    )
    source = path.read_text(encoding='utf-8')
    assert 'self.ns + "/joint_states"' not in source
    assert 'self.ns + "/" + group_name + "/joint_states"' in source


def test_simulation_hardware_transport_supports_ros2_control_sensors() -> None:
    """Keep simulator sensor data behind ros2_control sensor interfaces."""
    header = (
        RPP
        / 'experience'
        / 'physics-simulation'
        / 'physics_sim'
        / 'include'
        / 'physics_sim'
        / 'topic_based_hardware_interface.hpp'
    ).read_text(encoding='utf-8')
    source = (
        RPP
        / 'experience'
        / 'physics-simulation'
        / 'physics_sim'
        / 'src'
        / 'topic_based_hardware_interface.cpp'
    ).read_text(encoding='utf-8')
    assert 'geometry_msgs/msg/wrench_stamped.hpp' in header
    assert 'info_.sensors' in source
    assert 'wrench_topic' in source
    assert 'force.x' in source
    assert 'torque.z' in source
    assert 'create_publisher<geometry_msgs::msg::WrenchStamped>' not in source


def test_simulator_provider_selection_is_explicit_and_lazy() -> None:
    """Prevent unavailable providers from being silently substituted or eagerly imported."""
    path = (
        RPP
        / 'experience'
        / 'physics-simulation'
        / 'physics_sim'
        / 'physics_sim_py'
        / 'PhysicsSimulation.py'
    )
    source = path.read_text(encoding='utf-8')
    loader = path.with_name('provider_loader.py')
    loader_source = loader.read_text(encoding='utf-8')
    assert 'provider_loader import load_provider_type, provider_names' in source
    assert 'PROVIDER_MODULES' in loader_source
    assert 'def provider_names' in loader_source
    assert 'physics_sim.providers' in loader_source
    assert 'importlib.import_module' in loader_source
    assert 'no fallback engine will be selected' not in source
    assert 'Switching to Genesis' not in source
    assert 'Switching to Pybullet' not in source


def test_simulation_velocity_controller_allows_physics_timestep() -> None:
    """Allow observed simulation clock batches but retain a finite watchdog."""
    config = PANDA / 'config'
    simulation = yaml.safe_load((config / 'arm_controllers.yaml').read_text())[
        '$(var robot_ns)']['arm_forward_velocity_controller']['ros__parameters']
    # ROS parameter files may repeat the wildcard node key. Preserve each
    # section instead of letting safe_load collapse duplicate mapping keys.
    real_sections = yaml.compose((config / 'fr3_controllers.yaml').read_text())
    real = next(
        yaml.safe_load(yaml.serialize(section))['arm_forward_velocity_controller']['ros__parameters']
        for key, section in real_sections.value
        if key.value == '/**'
        and any(name.value == 'arm_forward_velocity_controller' for name, _ in section.value)
    )
    assert simulation['control_period_sec'] == 0.004
    assert simulation['max_update_period_sec'] == 0.040
    for period in (0.004166667, 0.008333334, 0.0125, 0.016666667, 0.020833334, 0.025):
        assert period < simulation['max_update_period_sec']
    assert simulation['max_update_period_sec'] < simulation['command_timeout_sec']
    assert real['control_period_sec'] == 0.001
    assert real['max_update_period_sec'] == 0.002


def test_simulation_driver_does_not_start_real_hardware() -> None:
    """Prevent vendor hardware bringup from leaking into simulation."""
    path = PANDA / 'launch' / 'robot_driver_sim.launch.py'
    source = path.read_text(encoding='utf-8')
    assert 'franka_continuous_gripper' not in source
    assert "'use_upstream_franka': 'false'" in source
    assert "'generate_ros2_control_tag': 'true'" in source


def test_sim_scene_and_sim_control_split_boundary() -> None:
    """Keep physics/cameras in sim_scene and ros2_control/RSP/gripper in sim_control."""
    sim_scene = (PANDA / 'launch' / 'sim_scene.launch.py').read_text(encoding='utf-8')
    sim_control = (PANDA / 'launch' / 'sim_control.launch.py').read_text(encoding='utf-8')
    wait_script = (PANDA / 'scripts' / 'wait_for_sim_ready.py').read_text(encoding='utf-8')
    assert 'robot_control.launch.py' not in sim_scene
    assert 'sim_gripper_bridge.py' not in sim_scene
    assert "'start_robot_state_publisher': 'false'" in sim_scene
    assert "'start_sim_colliders': 'false'" in sim_scene
    assert 'wait_for_sim_ready.py' in sim_control
    assert "'start_moveit': 'false'" in sim_control
    assert "executable='robot_state_publisher'" in sim_control
    assert 'robot_control.launch.py' in sim_control
    assert 'sim_gripper_bridge.py' in sim_control
    assert '/clock' in wait_script
    assert '/arm/joint_states' in wait_script


@needs_ros
def test_controller_manager_affinity_is_optional() -> None:
    """Leave controller-manager affinity unchanged by default."""
    assert _load_launch_module()._controller_manager_prefix('') is None


@needs_ros
def test_explicit_dds_config_does_not_require_source_workspace(tmp_path, monkeypatch) -> None:
    config = tmp_path / 'dds.xml'
    config.write_text('<CycloneDDS/>')
    monkeypatch.setenv('CYCLONEDDS_URI', config.as_uri())
    assert _load_launch_module()._cyclonedds_config() == str(config)


@needs_ros
def test_missing_explicit_dds_config_is_not_silently_replaced(tmp_path, monkeypatch) -> None:
    monkeypatch.setenv('CYCLONEDDS_URI', str(tmp_path / 'missing.xml'))
    with pytest.raises(FileNotFoundError, match='Configured CycloneDDS'):
        _load_launch_module()._cyclonedds_config()


@pytest.mark.parametrize('upstream', ['false', 'true'])
@needs_ros
def test_xacro_can_build_without_its_own_installed_package(monkeypatch, upstream) -> None:
    import ament_index_python.packages
    import xacro

    original = ament_index_python.packages.get_package_share_directory

    def dependency_share(package):
        if package == 'panda_umi_description':
            raise AssertionError('Self-package lookup requires a pre-existing installation')
        return original(package)

    monkeypatch.setattr(ament_index_python.packages, 'get_package_share_directory', dependency_share)
    path = PANDA / 'urdf/panda_umi.urdf.xacro'
    robot = xacro.process_file(str(path), mappings={
        'prefix': 'panda_umi_', 'use_upstream_franka': upstream,
        'is_simulation': 'false', 'with_sc': 'false',
    })
    names = {joint.getAttribute('name') for joint in robot.getElementsByTagName('joint')}
    assert {f'panda_umi_fr3_joint{i}' for i in range(1, 8)} <= names


@pytest.mark.parametrize('upstream', ['false', 'true'])
@needs_ros
def test_panda_urdf_contains_no_table_or_pole_links(upstream) -> None:
    """Issue #24: robot descriptions carry no workspace table or pole links."""
    import xacro

    path = PANDA / 'urdf/panda_umi.urdf.xacro'
    robot = xacro.process_file(str(path), mappings={
        'prefix': 'panda_umi_', 'use_upstream_franka': upstream, 'is_simulation': 'false',
    })
    links = {link.getAttribute('name') for link in robot.getElementsByTagName('link')}
    assert 'panda_umi_table' not in links
    assert not any('pole_cam' in name for name in links)
    assert 'panda_umi_fr3_link0' in links


@needs_ros
def test_controller_manager_affinity_uses_taskset() -> None:
    """Apply valid taskset CPU-list syntax."""
    prefix = _load_launch_module()._controller_manager_prefix(' 20-21 ')
    assert prefix == 'taskset --cpu-list 20-21'


@needs_ros
def test_controller_manager_affinity_rejects_shell_input() -> None:
    """Reject values outside taskset CPU-list syntax."""
    with pytest.raises(ValueError, match='taskset CPU-list syntax'):
        _load_launch_module()._controller_manager_prefix('20; other-command')


def test_launch_does_not_include_franka_bringup() -> None:
    """Keep vendor launch integration owned by Panda UMI."""
    path = PANDA / 'launch' / 'robot_driver_real.launch.py'
    assert 'franka_bringup' not in path.read_text(encoding='utf-8')


def test_real_gripper_has_one_continuous_owner() -> None:
    """Launch the continuous adapter rather than the stock action server."""
    path = PANDA / 'launch' / 'robot_driver_real.launch.py'
    source = path.read_text(encoding='utf-8')
    assert "package='franka_continuous_gripper'" in source
    assert "executable='franka_continuous_gripper_node'" in source
    assert "name='franka_gripper'" in source
    assert "package='franka_gripper'" not in source


def test_continuous_gripper_is_real_hardware_only() -> None:
    """Leave fake hardware and simulation on their ros2_control path."""
    path = PANDA / 'launch' / 'robot_driver_real.launch.py'
    source = path.read_text(encoding='utf-8')
    assert 'if load_gripper and not use_fake_hardware:' in source
    assert 'fake_gripper_state_publisher.py' not in source


def test_real_controller_manager_has_no_gripper_controller() -> None:
    """Keep ros2_control gripper controllers out of the real manager."""
    path = PANDA / 'config' / 'fr3_controllers.yaml'
    assert 'gripper_' not in path.read_text(encoding='utf-8')


def test_gripper_ros2_control_group_is_simulation_only() -> None:
    """Retain simulated gripper controllers without spawning them on hardware."""
    config_dir = PANDA / 'config'
    defaults = (config_dir / 'default_params.yaml').read_text(encoding='utf-8')
    controllers = (config_dir / 'gripper_controllers.yaml').read_text(
        encoding='utf-8'
    )
    assert 'spawn_on_real: false' in defaults
    assert 'gripper_forward_position_controller' in controllers
    assert 'gripper_joint_trajectory_controller' in controllers
    assert 'gripper_action_controller' in controllers


def test_sim_control_launches_robot_only_description() -> None:
    """Simulated control renders the robot-only URDF without table or pole args."""
    sim_control = (PANDA / 'launch' / 'sim_control.launch.py').read_text(encoding='utf-8')
    assert "' is_simulation:=true'" in sim_control
    assert 'sim_pole_bodies' not in sim_control
    assert 'table_collision_z_offset' not in sim_control


def test_pole_macro_uses_realsense_d455_mesh_and_cmake_tracks_depends() -> None:
    """Replace placeholder pole camera cubes with D455 STL and track xacro depends."""
    macro = (PANDA / 'urdf' / 'objects' / 'pole_with_cam_macro.xacro').read_text(encoding='utf-8')
    assert 'package://realsense2_description/meshes/d455.stl' in macro
    assert '0.001 0.001 0.001' in macro
    assert '0.023 0.042 0.042' not in macro
    assert 'cylinder' not in macro

    cmake = (PANDA / 'CMakeLists.txt').read_text(encoding='utf-8')
    assert cmake.count('DEPENDS ${panda_umi_xacro_dependencies}') >= 5


@needs_ros
def test_pole_urdf_modes_and_d455_pose_alignment() -> None:
    """Verify standalone pole URDF and robot-only Panda URDF without embedded poles."""
    import math
    import xml.etree.ElementTree as ET
    import xacro

    d455_uri = 'package://realsense2_description/meshes/d455.stl'
    roles = ('back_yn', 'front_yn', 'back_yp', 'front_yp')
    urdf_dir = PANDA / 'urdf'

    def _expand(rel: str, mappings: dict) -> ET.Element:
        doc = xacro.process_file(str(urdf_dir / rel), mappings=mappings)
        return ET.fromstring(doc.toxml())  # nosec B314

    sim_robot = _expand('panda_umi.urdf.xacro', {
        'robot_name': 'panda_umi',
        'prefix': 'panda_umi_',
        'sim_prefix': 'physics_sim',
        'is_simulation': 'true',
        'use_upstream_franka': 'false',
    })
    sim_links = {el.attrib['name'] for el in sim_robot.findall('link')}
    assert 'panda_umi_d405_color_optical_frame' in sim_links
    assert 'panda_umi_table' not in sim_links
    for index in range(1, 5):
        assert f'panda_umi_pole_cam{index}_base_link' not in sim_links
    for role in roles:
        assert f'{role}_base_link' not in sim_links

    pole = _expand('objects/pole_with_cam.urdf.xacro', {
        'is_simulation': 'true',
        'prefix': 'back_yn_',
    })
    pole_links = {el.attrib['name']: el for el in pole.findall('link')}
    pole_joints = {el.attrib['name']: el for el in pole.findall('joint')}
    assert not pole_links['back_yn_base_link'].findall('.//visual//mesh')
    cam_link = pole_links['back_yn_camera_link']
    assert [m.attrib['filename'] for m in cam_link.findall('.//visual//mesh')] == [d455_uri]
    assert not cam_link.findall('.//visual//box')
    assert not cam_link.findall('.//visual//cylinder')

    front_x = float(cam_link.find('visual/origin').attrib['xyz'].split()[0])
    optical_origin = pole_joints['back_yn_color_optical_joint'].find('origin')
    optical_x = float(optical_origin.attrib['xyz'].split()[0])
    assert optical_x - front_x >= 0.002

    static_pole = _expand('objects/pole_with_cam.urdf.xacro', {
        'is_simulation': 'false',
        'prefix': 'back_yn_',
    })
    static_pole_links = {el.attrib['name']: el for el in static_pole.findall('link')}
    static_d455 = next(
        v for v in static_pole_links['back_yn_base_link'].findall('visual')
        if v.find('geometry/mesh') is not None
    )
    static_xyz = [float(v) for v in static_d455.find('origin').attrib['xyz'].split()]
    static_rpy = [float(v) for v in static_d455.find('origin').attrib['rpy'].split()]
    assert math.isclose(static_xyz[0], 0.01 + front_x * 0.5, abs_tol=1e-9)
    assert math.isclose(static_xyz[1], front_x * 0.5, abs_tol=1e-9)
    assert math.isclose(static_xyz[2], 0.55 - front_x * math.cos(math.pi / 4.0), abs_tol=1e-9)
    assert math.isclose(static_rpy[0], 3.0 * math.pi / 4.0, abs_tol=1e-9)
    assert math.isclose(static_rpy[1], 0.0, abs_tol=1e-9)
    assert math.isclose(static_rpy[2], 3.0 * math.pi / 4.0, abs_tol=1e-9)
