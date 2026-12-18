#!/usr/bin/env python3
# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import json
import os.path
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from physics_sim.srv import AddBody
from physics_sim.srv import SetCamera
from physics_sim.msg import JointGroup
from physics_sim.srv import SetBodyJoints
from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from std_srvs.srv import Trigger
from physics_sim_py.scene_config import load_scene_config


def make_set_joints_request(body_id, joint_values, joint_indices=None):
    req = SetBodyJoints.Request()
    req.body_id = body_id
    req.joint_values = joint_values
    if joint_indices is None:
        req.joint_indices = [i for i in range(len(joint_values))]
    return req


def make_set_camera_request(pos, dist, pitch, yaw):
    req = SetCamera.Request()
    req.pos = pos
    req.dist = dist
    req.pitch = pitch
    req.yaw = yaw
    return req


def find_ros_resource(file_name):
    """
    Find the file in the ROS package path
    :param file_name: Name of the file to find
    :return: Full path to the file
    """

    if not file_name:
        return ''

    if os.path.isfile(file_name):
        return file_name

    pkg_name = file_name.split('/')[0]
    file_name = '/'.join(file_name.split('/')[1:])

    try:
        print(f"Trying to find {file_name} in package {pkg_name}")
        file_name = get_package_share_directory(pkg_name) + '/' + file_name
    except PackageNotFoundError as e:
        print(f"PackageNotFoundError: {e}")

    return file_name


def make_add_body_request(name, urdf, pos, rot, fixed, agent, joint_groups, joint_values, options, sensors, frame_prefix=""):
    """
    Create an AddBody service request.
    
    Args:
        name: Unique name for this body instance
        urdf: Path to URDF file (can be package-relative)
        pos: Initial position [x, y, z]
        rot: Initial orientation quaternion [x, y, z, w]
        fixed: If True, body is fixed in place
        agent: If True, body is a controlled agent
        joint_groups: Dict mapping group names to joint indices
        joint_values: Initial joint values
        options: Custom options dict
        sensors: Sensor configuration list
        frame_prefix: TF frame prefix for multi-robot support (e.g., 'r1_').
                     If not specified, derived from body name + '_' for agents.
    """
    req = AddBody.Request()
    req.name = name

    # Find the URDF file in the package path
    urdf_path = find_ros_resource(urdf)
    print(f"[DEBUG] BodySpawner: Resolved URDF path: {urdf} -> {urdf_path}")

    req.urdf_file = urdf_path
    req.position = pos
    req.orientation = rot
    req.fixed_base = fixed
    req.agent = agent
    req.joint_values = joint_values
    req.joint_groups = list()
    for gname, gindices in joint_groups.items():
        g_joints = JointGroup()
        g_joints.group_name = gname
        g_joints.joint_indices = gindices
        req.joint_groups.append(g_joints)
    req.custom_options = json.dumps(options)
    req.sensors = json.dumps(sensors)
    req.frame_prefix = frame_prefix
    return req


class ObjectSpawner(Node):
    def __init__(self):
        super().__init__('object_spawner')

        self.declare_parameter(
            "config_file",
            str(Path(get_package_share_directory("physics_sim")) / "config" / "example_scene.yaml"),
        )
        self.declare_parameter("service_name", "/physics_sim_ros/add_body")
        self._srv_name = self.get_parameter("service_name").get_parameter_value().string_value
        self.cli = self.create_client(AddBody, self._srv_name)
        self.req = AddBody.Request()

        self.declare_parameter("cam_service_name", "/physics_sim_ros/set_camera")
        self._cam_srv_name = self.get_parameter("cam_service_name").get_parameter_value().string_value
        self.cam_cli = self.create_client(SetCamera, self._cam_srv_name)
        self.cam_req = SetCamera.Request()

        self.declare_parameter("joints_service_name", "/physics_sim_ros/set_body_joints")
        self._joints_srv_name = self.get_parameter("joints_service_name").get_parameter_value().string_value
        self.joints_cli = self.create_client(SetBodyJoints, self._joints_srv_name)
        self.joints_req = SetBodyJoints.Request()

        self.declare_parameter("build_service_name", "/physics_sim_ros/build")
        self._build_srv_name = self.get_parameter("build_service_name").get_parameter_value().string_value
        self.build_cli = self.create_client(Trigger, self._build_srv_name)
        self.build_req = Trigger.Request()

        while not self.cam_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('SetCamera service not available, waiting again...')

        while not self.cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('AddBody service not available, waiting again...')

        while not self.build_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Build service not available, waiting again...')

        # EXAMPLE: Spawn floor
        # self.req = make_add_body_request(name="floor",
        #                                  urdf="$SURROGATE_WS/src/surrogate-ai-robotics/physics_sim_py/meshes/floor/floor.urdf",
        #                                  pos=(0., 0., 0.),
        #                                  rot=(0., 0., 0., 1.),
        #                                  fixed=True,
        #                                  agent=False,
        #                                  joint_groups={},
        #                                  joint_values=[])

        # EXAMPLE: Spawn robot
        # req = make_add_body_request(name="ur5",
        #                             urdf="$SURROGATE_WS/ros1/src/surrogate-robotics-platform/ur5_custom_description/urdf/ur5e_custom_bullet.urdf",
        #                             pos=(0, 0, 0),
        #                             rot=(0, 0, 0, 1),
        #                             fixed=True,
        #                             agent=True,
        #                             joint_groups={"arm": [0, 1, 2, 3, 4, 5],
        #                                           "gripper": [6, 7, 8, 9, 10, 11, 12, 13, 14, 15]},
        #                             joint_values=[-1.57, -1.57, -1.57, -1.57, 1.57, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0])

    def send_request(self, req):
        res = self.cli.call_async(req)
        response = None
        while rclpy.ok():
            rclpy.spin_once(self)
            if res.done():
                try:
                    response = res.result()
                except Exception as e:
                    self.get_logger().info('Service call failed %r' % (e,))
                else:
                    self.get_logger().info(f'AddBody result: {response.body_id} -> {response.response_string}')
                    if response.body_id < 0:
                        raise RuntimeError(
                            f"Failed to add body: {response.response_string}"
                        )
                break
        return response.body_id

    def send_cam_request(self, req):
        res = self.cam_cli.call_async(req)
        while rclpy.ok():
            rclpy.spin_once(self)
            if res.done():
                try:
                    response = res.result()
                except Exception as e:
                    self.get_logger().info('Service call failed %r' % (e,))
                else:
                    self.get_logger().info(f'SetCamera(pos:{req.pos}, dist:{req.dist} pitch:{req.pitch} yaw:{req.yaw}) '
                                           f'-> result: {response.response_string}')
                break

    def send_joints_request(self, req):
        res = self.joints_cli.call_async(req)
        while rclpy.ok():
            rclpy.spin_once(self)
            if res.done():
                try:
                    response = res.result()
                except Exception as e:
                    self.get_logger().info('Service call failed %r' % (e,))
                else:
                    self.get_logger().info(f'SetBodyJoints(body_id:{req.body_id}, joints:{req.joint_values}) '
                                           f'-> result: {response.response_string}')
                break

    def send_build_request(self):
        self.get_logger().info(f"Sending request to build simulation.")
        res = self.build_cli.call_async(self.build_req)
        while rclpy.ok():
            rclpy.spin_once(self)
            if res.done():
                try:
                    response = res.result()
                except Exception as e:
                    self.get_logger().info('Service call failed %r' % (e,))
                else:
                    self.get_logger().info(f'Build result: {response.message}')
                break
            else:
                self.get_logger().info(f"Waiting for build service to finish...")
                time.sleep(0.1)

def main(args=None):
    rclpy.init(args=args)

    obj_spawner = ObjectSpawner()

    # Load body list from config file, including any composed scene files.
    config_file = obj_spawner.get_parameter("config_file").get_parameter_value().string_value
    bodies = load_scene_config(config_file)

    # Pretty print the loaded bodies
    obj_spawner.get_logger().info("LOADING CONFIGURATION:")
    for key, val in bodies.items():
        obj_spawner.get_logger().info(f"Loaded body: {key} -> {val}")

    for body in bodies["bodies"]:
        custom_opts = body["custom_options"] if "custom_options" in body.keys() else {}
        sensors = body["sensors"] if "sensors" in body.keys() else []

        # Merge motor_params into custom_options so they flow through the
        # ROS service call and reach every physics backend identically.
        if "motor_params" in body:
            custom_opts["motor_params"] = body["motor_params"]

        # Include joint_groups in options so backends can resolve
        # per-group motor parameter overrides.
        if body.get("joint_groups"):
            custom_opts["joint_groups"] = body["joint_groups"]
        
        # Derive frame_prefix from body configuration or body name
        # If 'frame_prefix' is explicitly set in config, use it
        # Otherwise, for agents (robots), derive from body name: "robotname" -> "robotname_"
        # For non-agents (objects), default to empty (no prefix)
        if "frame_prefix" in body:
            frame_prefix = body["frame_prefix"]
        elif body["agent"]:
            # For robot agents, use body name as prefix with trailing underscore
            frame_prefix = f"{body['name']}_"
        else:
            frame_prefix = ""
        
        add_req = make_add_body_request(name=body["name"],
                                        urdf=body["urdf"],
                                        pos=body["pos"],
                                        rot=body["rot"],
                                        fixed=body["fixed"],
                                        agent=body["agent"],
                                        joint_groups=body["joint_groups"],
                                        joint_values=body["joint_values"],
                                        options=custom_opts,
                                        sensors=sensors,
                                        frame_prefix=frame_prefix)
        body['body_id'] = obj_spawner.send_request(add_req)

    # Some simulations need building before setting any values. Request
    # the simulation to build and after set the camera and
    # the articulated body joints
    obj_spawner.send_build_request()
    for body in bodies['bodies']:
        if len(body['joint_values']) == 0:
            continue
        req = make_set_joints_request(
            body_id = body['body_id'],
            joint_values=body['joint_values'],
        )
        obj_spawner.send_joints_request(req)

    if "camera" in bodies.keys():
        camera = bodies["camera"]
        cam_req = make_set_camera_request(pos=camera["pos"],
                                          dist=camera["dist"],
                                          pitch=camera["pitch"],
                                          yaw=camera["yaw"])

        obj_spawner.send_cam_request(cam_req)


if __name__ == "__main__":
    main()
