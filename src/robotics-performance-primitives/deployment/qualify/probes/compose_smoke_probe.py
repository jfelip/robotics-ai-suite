# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Passive cross-container checks for the isolated fake-hardware Compose test."""

import json
import time

import rclpy
from controller_manager_msgs.srv import ListControllers
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger


def main() -> None:
    rclpy.init()
    node = rclpy.create_node("compose_passive_validation")
    states = []
    subscription = node.create_subscription(
        JointState, "/panda_umi/franka/joint_states", states.append, 10,
    )

    def call(service_type, name, request):
        client = node.create_client(service_type, name)
        assert client.wait_for_service(timeout_sec=15), f"Missing service: {name}"
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=5)
        assert future.done(), f"Service timed out: {name}"
        return future.result()

    try:
        deadline = time.monotonic() + 25
        expected = {f"panda_umi_fr3_joint{i}" for i in range(1, 8)}
        while not states or not expected <= set(states[-1].name):
            assert time.monotonic() < deadline, (
                f"No fake-hardware joint feedback across DDS; nodes={node.get_node_names_and_namespaces()}"
            )
            rclpy.spin_once(node, timeout_sec=0.1)
        controllers = call(
            ListControllers, "/panda_umi/controller_manager/list_controllers", ListControllers.Request(),
        )
        active = [controller.name for controller in controllers.controller if controller.state == "active"]
        assert active == ["joint_state_broadcaster"], active
        parameters = call(
            GetParameters, "/action_chunk_executor/get_parameters",
            GetParameters.Request(names=["action_dimension", "twist_topic", "prepare_on_start"]),
        )
        assert parameters.values[0].integer_value == 10
        assert parameters.values[1].string_value == "/panda_umi/arm/twist_cmd"
        assert parameters.values[2].type == 1 and not parameters.values[2].bool_value
        parameters = call(
            GetParameters, "/manipulation_coordinator/get_parameters",
            GetParameters.Request(names=["action_chunk_motion_profile", "semantic_tracks_topic"]),
        )
        assert [value.string_value for value in parameters.values] == [
            "pd", "/multiview_semantic_surflet_fusion/tracks"]
        status = call(Trigger, "/mode_orchestrator/get_status", Trigger.Request())
        assert status.success
        assert json.loads(status.message)["mode"] == "independent"
        print("PASS: cross-container DDS, mounted parameters, mode status and disarmed fake hardware")
    finally:
        node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
