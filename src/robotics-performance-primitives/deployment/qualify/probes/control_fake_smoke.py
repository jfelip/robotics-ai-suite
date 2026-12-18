# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Test fake hardware inside the control image with no network/devices/capabilities."""

import os
import math
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import rclpy
from controller_manager_msgs.srv import ListControllers
from sensor_msgs.msg import JointState


def main() -> None:
    with tempfile.TemporaryDirectory() as directory:
        root = Path(directory)
        dds = root / "dds.xml"
        dds.write_text("<CycloneDDS/>")
        os.environ.update({
            "ROS_DOMAIN_ID": "219",
            "RMW_IMPLEMENTATION": "rmw_cyclonedds_cpp",
            "CYCLONEDDS_URI": str(dds),
        })
        command = [
            "ros2", "launch", "panda_umi_description", "robot_driver_real.launch.py",
            "robot_ns:=panda_umi", "tf_prefix:=panda_umi_",
            "robot_description_file:=/opt/rpp/share/panda_umi_description/urdf/panda_umi.urdf.xacro",
            "use_fake_hardware:=true", "start_gripper_node:=false",
            "start_control_controllers:=false",
        ]
        with (root / "launch.log").open("w") as log:
            process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
            rclpy.init()
            node = rclpy.create_node("fake_hardware_validation")
            states = []
            subscription = node.create_subscription(
                JointState, "/panda_umi/franka/joint_states", states.append, 10,
            )
            try:
                deadline = time.monotonic() + 30.0
                expected = {f"panda_umi_fr3_joint{i}" for i in range(1, 8)}
                while not states or not expected <= set(states[-1].name):
                    assert process.poll() is None, (root / "launch.log").read_text()
                    assert time.monotonic() < deadline, (root / "launch.log").read_text()
                    rclpy.spin_once(node, timeout_sec=0.1)
                assert all(math.isfinite(value) for value in states[-1].position)
                client = node.create_client(ListControllers, "/panda_umi/controller_manager/list_controllers")
                assert client.wait_for_service(timeout_sec=5)
                future = client.call_async(ListControllers.Request())
                rclpy.spin_until_future_complete(node, future, timeout_sec=5)
                assert future.done()
                active = [controller.name for controller in future.result().controller
                          if controller.state == "active"]
                assert active == ["joint_state_broadcaster"], active
                print("PASS: fake hardware publishes seven arm joints; only state broadcaster active")
            finally:
                node.destroy_subscription(subscription)
                node.destroy_node()
                rclpy.try_shutdown()
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=5)


if __name__ == "__main__":
    main()
