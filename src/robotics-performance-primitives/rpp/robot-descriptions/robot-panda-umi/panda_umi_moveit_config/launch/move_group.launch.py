import os
import xml.etree.ElementTree as ET
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue


def load_yaml(full_path):
    with open(full_path, "r", encoding="utf-8") as f:
        return yaml.safe_load(f) or {}


def prefix_srdf(srdf_content: str, tf_prefix: str) -> str:
    if not tf_prefix:
        return srdf_content

    root = ET.fromstring(srdf_content)  # nosec B314: local model file, not untrusted input
    for element in root.iter():
        if "name" in element.attrib and element.tag in {"joint", "passive_joint", "link"}:
            element.attrib["name"] = f"{tf_prefix}{element.attrib['name']}"
        if "base_link" in element.attrib:
            element.attrib["base_link"] = f"{tf_prefix}{element.attrib['base_link']}"
        if "tip_link" in element.attrib:
            element.attrib["tip_link"] = f"{tf_prefix}{element.attrib['tip_link']}"
        if "link1" in element.attrib:
            element.attrib["link1"] = f"{tf_prefix}{element.attrib['link1']}"
        if "link2" in element.attrib:
            element.attrib["link2"] = f"{tf_prefix}{element.attrib['link2']}"
    return ET.tostring(root, encoding="unicode")


def prefix_joint_limits(joint_limits: dict, tf_prefix: str) -> dict:
    if not tf_prefix:
        return joint_limits
    prefixed = dict(joint_limits)
    source_limits = joint_limits.get("joint_limits", {})
    prefixed["joint_limits"] = {
        f"{tf_prefix}{joint_name}": config for joint_name, config in source_limits.items()
    }
    return prefixed


def prefix_moveit_controllers(moveit_controllers: dict, tf_prefix: str) -> dict:
    if not tf_prefix:
        return moveit_controllers
    manager = moveit_controllers.get("moveit_simple_controller_manager", {})
    for controller_name in manager.get("controller_names", []):
        controller = manager.get(controller_name)
        if controller and "joints" in controller:
            controller["joints"] = [
                f"{tf_prefix}{joint_name}" for joint_name in controller["joints"]
            ]
    return moveit_controllers


def launch_setup(context, *args, **kwargs):
    robot_name = "panda_umi"
    robot_ns = LaunchConfiguration("robot_ns").perform(context)
    tf_prefix = LaunchConfiguration("tf_prefix").perform(context)
    use_upstream_franka = LaunchConfiguration("use_upstream_franka").perform(context)
    robot_description_file = LaunchConfiguration("robot_description_file").perform(context)
    moveit_tf_prefix = tf_prefix

    moveit_pkg = "panda_umi_moveit_config"
    moveit_share = get_package_share_directory(moveit_pkg)

    if not robot_description_file:
        robot_description_file = os.path.join(
            get_package_share_directory("panda_umi_description"),
            "urdf",
            "panda_umi.urdf.xacro",
        )

    robot_description_content = Command([
        FindExecutable(name="xacro"),
        " ",
        robot_description_file,
        " robot_name:=", robot_name,
        " prefix:=", moveit_tf_prefix,
        " is_simulation:=false",
        " use_upstream_franka:=", use_upstream_franka,
        " ros2_control_real:=false",
    ])
    robot_description = {
        "robot_description": ParameterValue(robot_description_content, value_type=str)
    }

    srdf_path = os.path.join(moveit_share, "config", "panda_umi.srdf")
    with open(srdf_path, "r", encoding="utf-8") as f:
        srdf_content = prefix_srdf(f.read(), moveit_tf_prefix)

    kinematics = load_yaml(os.path.join(moveit_share, "config", "kinematics.yaml"))
    joint_limits_yaml = prefix_joint_limits(
        load_yaml(os.path.join(moveit_share, "config", "joint_limits.yaml")),
        moveit_tf_prefix,
    )
    moveit_controllers = prefix_moveit_controllers(
        load_yaml(os.path.join(moveit_share, "config", "moveit_controllers.yaml")),
        moveit_tf_prefix,
    )

    ompl_planning_path = os.path.join(moveit_share, "config", "ompl_planning.yaml")
    if not os.path.exists(ompl_planning_path):
        ompl_planning_path = os.path.join(
            get_package_share_directory("moveit_configs_utils"),
            "default_configs",
            "ompl_planning.yaml",
        )
    ompl_planning = load_yaml(ompl_planning_path)

    ompl_defaults_path = os.path.join(
        get_package_share_directory("moveit_configs_utils"),
        "default_configs",
        "ompl_defaults.yaml",
    )
    if os.path.exists(ompl_defaults_path):
        ompl_planning.update(load_yaml(ompl_defaults_path))

    move_group_params = {
        **robot_description,
        "robot_description_semantic": srdf_content,
        "robot_description_kinematics": kinematics,
        "robot_description_planning": joint_limits_yaml,
        "planning_pipelines": ["ompl"],
        "default_planning_pipeline": "ompl",
        "ompl": ompl_planning,
        "publish_robot_description": False,
        "publish_robot_description_semantic": True,
        "publish_planning_scene": True,
        "publish_geometry_updates": True,
        "publish_state_updates": True,
        "publish_transforms_updates": True,
        "monitor_dynamics": False,
        "moveit_manage_controllers": True,
        "trajectory_execution.allowed_execution_duration_scaling": 4.0,
        "trajectory_execution.allowed_goal_duration_margin": 2.0,
        "trajectory_execution.allowed_start_tolerance": 0.05,
    }
    move_group_params.update(moveit_controllers)

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        namespace=robot_ns,
        output="both",
        parameters=[
            move_group_params,
            {"use_sim_time": False},
        ],
    )

    return [move_group_node]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot_ns", default_value="panda_umi"),
        DeclareLaunchArgument("tf_prefix", default_value=""),
        DeclareLaunchArgument("use_upstream_franka", default_value="false"),
        DeclareLaunchArgument("robot_description_file", default_value=""),
        OpaqueFunction(function=launch_setup),
    ])
