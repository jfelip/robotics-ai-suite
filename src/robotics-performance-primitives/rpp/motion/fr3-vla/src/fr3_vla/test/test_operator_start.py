# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

from types import SimpleNamespace
import unittest
from unittest.mock import Mock, call, patch

from fr3_vla.pi05.operator_control import Operator


class OperatorStartTest(unittest.TestCase):
    def setUp(self):
        self.node = Mock(motion_cancelled=False)
        self.node.stop_gripper.return_value = True
        self.node.wait_gripper_open.return_value = True
        self.node.home_via_velocity.return_value = True
        self.node.ensure_peg_enabled.return_value = True
        self.node.engage.return_value = True
        self.controller = Mock()
        self.controller.start.return_value = True
        args = SimpleNamespace(dry_run=False, duration=20, dump_dir="/tmp/observations")
        self.operator = Operator(self.node, self.controller, args)
        self.events = Mock()
        for name in ("open_gripper", "wait_gripper_open", "home_via_velocity", "engage"):
            self.events.attach_mock(getattr(self.node, name), name)
        self.events.attach_mock(self.controller.start, "inference")

    @patch("fr3_vla.pi05.operator_control.time.sleep")
    def test_opens_fully_and_homes_before_inference_even_if_previously_open(self, _sleep):
        self.node.gripper_is_open.return_value = True
        self.assertTrue(self.operator._start_sequence())
        self.assertEqual(self.events.mock_calls, [
            call.open_gripper(), call.wait_gripper_open(timeout_s=3.0),
            call.home_via_velocity(), call.engage(),
            call.inference(20, self.operator._set_state, self.operator._set_event),
        ])

    def test_gripper_failure_blocks_homing_and_inference(self):
        self.node.wait_gripper_open.return_value = False
        self.assertFalse(self.operator._start_sequence())
        self.node.home_via_velocity.assert_not_called()
        self.controller.start.assert_not_called()

    def test_homing_failure_blocks_inference(self):
        self.node.home_via_velocity.return_value = False
        self.assertFalse(self.operator._start_sequence())
        self.node.engage.assert_not_called()
        self.controller.start.assert_not_called()

    def test_cancel_during_seed_delay_prevents_engaging_or_inference(self):
        def cancel(_duration):
            self.node.motion_cancelled = True

        with patch("fr3_vla.pi05.operator_control.time.sleep", side_effect=cancel):
            self.assertFalse(self.operator._start_sequence())
        self.node.engage.assert_not_called()
        self.controller.start.assert_not_called()

    def test_stop_cancels_motion_without_homing_or_opening_the_gripper(self):
        self.operator.engaged = True
        self.node.disengage.return_value = True
        self.assertTrue(self.operator.stop())
        self.node.cancel_motion.assert_called_once()
        self.controller.stop.assert_called_once_with(join=True)
        self.node.stop_gripper.assert_called_once()
        self.node.disengage.assert_called_once()
        self.node.set_publishing.assert_called_once_with(False)
        self.node.open_gripper.assert_not_called()
        self.node.home_via_velocity.assert_not_called()


class DirectGripperOpenCheckTest(unittest.TestCase):
    def test_gripper_is_open_uses_reported_max_width_not_nominal_norm(self):
        import sys
        import threading
        import types

        stubs = {}
        if "franka_continuous_gripper_msgs.msg" not in sys.modules:
            pkg = types.ModuleType("franka_continuous_gripper_msgs")
            msg = types.ModuleType("franka_continuous_gripper_msgs.msg")
            msg.GripperState = object
            stubs = {
                "franka_continuous_gripper_msgs": pkg,
                "franka_continuous_gripper_msgs.msg": msg,
            }
            sys.modules.update(stubs)

        try:
            from fr3_vla.gripper_targets import GripperTargetConfig, GripperTargets
            from fr3_vla.pi05.gripper import DirectGripperMixin

            class DummyHost(DirectGripperMixin):
                def __init__(self):
                    self._lock = threading.Lock()
                    self._hand_max_width = 0.08
                    self._gripper_open_threshold = 0.99
                    self._grip_norm = 0.0
                    self._grip_width_m = None
                    self._grip_max_width_m = None
                    self._gripper = GripperTargets(GripperTargetConfig())

                def get_logger(self):
                    return Mock()

            host = DummyHost()
            host._on_gripper_state(SimpleNamespace(position=0.078, max_width=0.078))
            self.assertAlmostEqual(host._grip_norm, 0.975, places=3)
            self.assertTrue(host.gripper_is_open())

            host._on_gripper_state(SimpleNamespace(position=0.070, max_width=0.078))
            self.assertFalse(host.gripper_is_open())
        finally:
            for name in stubs:
                sys.modules.pop(name, None)


if __name__ == "__main__":
    unittest.main()
