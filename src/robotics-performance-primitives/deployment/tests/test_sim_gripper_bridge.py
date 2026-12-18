# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import importlib.util
from pathlib import Path
import sys
import types


SCRIPT = (
    Path(__file__).resolve().parents[2]
    / "rpp/robot-descriptions/robot-panda-umi/panda_umi_description/scripts/sim_gripper_bridge.py"
)


def _load_bridge_module(monkeypatch):
    published_controller = []
    published_states = []
    subscriptions = []

    class FakeParam:
        def __init__(self, value):
            self.value = value

    class FakeClock:
        def now(self):
            return types.SimpleNamespace(to_msg=lambda: "stamp")

    class FakePublisher:
        def __init__(self, bucket):
            self._bucket = bucket

        def publish(self, msg):
            self._bucket.append(msg)

    class FakeNode:
        def __init__(self, _name):
            self._clock = FakeClock()

        def declare_parameter(self, _name, default):
            return FakeParam(default)

        def create_publisher(self, msg_type, _topic, _qos):
            return FakePublisher(published_states if msg_type.__name__ == "GripperState" else published_controller)

        def create_subscription(self, _msg_type, topic, cb, _qos):
            subscriptions.append((topic, cb))

        def create_service(self, _srv_type, _topic, _cb):
            return None

        def create_timer(self, _period, _cb):
            return None

        def get_clock(self):
            return self._clock

    class Float64:
        def __init__(self, data=0.0):
            self.data = data

    class Float64MultiArray:
        def __init__(self, data=None):
            self.data = list(data or [])

    class GripperState:
        pass

    rclpy_mod = types.ModuleType("rclpy")
    rclpy_node_mod = types.ModuleType("rclpy.node")
    rclpy_node_mod.Node = FakeNode
    rclpy_qos_mod = types.ModuleType("rclpy.qos")
    rclpy_qos_mod.qos_profile_sensor_data = object()
    sensor_msgs_mod = types.ModuleType("sensor_msgs")
    sensor_msgs_msg_mod = types.ModuleType("sensor_msgs.msg")
    sensor_msgs_msg_mod.JointState = object
    std_srvs_mod = types.ModuleType("std_srvs")
    std_srvs_srv_mod = types.ModuleType("std_srvs.srv")
    std_srvs_srv_mod.Trigger = types.SimpleNamespace(Request=object, Response=types.SimpleNamespace)
    std_msgs_mod = types.ModuleType("std_msgs")
    std_msgs_msg_mod = types.ModuleType("std_msgs.msg")
    std_msgs_msg_mod.Float64 = Float64
    std_msgs_msg_mod.Float64MultiArray = Float64MultiArray
    gripper_msgs_mod = types.ModuleType("franka_continuous_gripper_msgs")
    gripper_msgs_msg_mod = types.ModuleType("franka_continuous_gripper_msgs.msg")
    gripper_msgs_msg_mod.GripperState = GripperState

    for name, mod in {
        "rclpy": rclpy_mod,
        "rclpy.node": rclpy_node_mod,
        "rclpy.qos": rclpy_qos_mod,
        "sensor_msgs": sensor_msgs_mod,
        "sensor_msgs.msg": sensor_msgs_msg_mod,
        "std_srvs": std_srvs_mod,
        "std_srvs.srv": std_srvs_srv_mod,
        "std_msgs": std_msgs_mod,
        "std_msgs.msg": std_msgs_msg_mod,
        "franka_continuous_gripper_msgs": gripper_msgs_mod,
        "franka_continuous_gripper_msgs.msg": gripper_msgs_msg_mod,
    }.items():
        monkeypatch.setitem(sys.modules, name, mod)

    spec = importlib.util.spec_from_file_location("sim_gripper_bridge_test", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module, published_controller, published_states, subscriptions, Float64


def test_sim_gripper_bridge_maps_effort_commands_to_closing_and_hold(monkeypatch):
    mod, controller_cmds, states, subscriptions, Float64 = _load_bridge_module(monkeypatch)
    bridge = mod.SimGripperBridge()
    topics = {topic for topic, _ in subscriptions}
    assert "/panda_umi/franka_gripper/command/position" in topics
    assert "/panda_umi/franka_gripper/command/effort" in topics

    # Simulate fingers stalled on a 4 cm object.
    bridge._finger_position = 0.02
    bridge._finger_velocity = 0.0

    bridge._on_effort(Float64(35.0))
    assert controller_cmds[-1].data == [0.0]
    bridge._publish_state()
    assert states[-1].active_mode == mod.EFFORT_MODE
    assert states[-1].commanded_effort == 35.0
    assert states[-1].is_grasped is True

    # Effort within the deadband holds current width and clears effort mode.
    bridge._on_effort(Float64(0.0))
    assert controller_cmds[-1].data == [0.02]
    bridge._publish_state()
    assert states[-1].active_mode == mod.STOPPED_MODE
    assert states[-1].commanded_effort == 0.0

    bridge._on_effort(Float64(-0.5))
    assert controller_cmds[-1].data == [0.02]
    bridge._publish_state()
    assert states[-1].active_mode == mod.STOPPED_MODE
    assert states[-1].commanded_effort == 0.0

    # Negative effort below the deadband opens the gripper with zero reported effort.
    bridge._on_effort(Float64(-1.1))
    assert controller_cmds[-1].data == [0.04]
    bridge._publish_state()
    assert states[-1].active_mode == mod.EFFORT_MODE
    assert states[-1].commanded_effort == 0.0
    assert states[-1].is_grasped is False

    # Position command restores position mode and opens fully.
    bridge._on_command(Float64(0.08))
    assert controller_cmds[-1].data == [0.04]
    bridge._publish_state()
    assert states[-1].active_mode == mod.POSITION_MODE
    assert states[-1].commanded_effort == 0.0

    # Non-finite commands are ignored.
    count = len(controller_cmds)
    bridge._on_effort(Float64(float("nan")))
    bridge._on_command(Float64(float("inf")))
    assert len(controller_cmds) == count
