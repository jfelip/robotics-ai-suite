#!/usr/bin/env python3
# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Expose Franka error recovery through a robot-agnostic Trigger service."""

from __future__ import annotations

import threading
from typing import Any

from action_msgs.msg import GoalStatus
from controller_manager_msgs.srv import (
    ListControllers,
    ListHardwareComponents,
    SetHardwareComponentState,
    SwitchController,
)
from franka_msgs.action import ErrorRecovery
from lifecycle_msgs.msg import State
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Trigger


class FrankaHardwareRecovery(Node):
    """Recover a reflex-stopped Franka and restore its state broadcaster."""

    def __init__(self) -> None:
        """Create clients for the recovery transaction."""
        super().__init__('franka_hardware_recovery')
        self.declare_parameter('recovery_action', 'action_server/error_recovery')
        self.declare_parameter('controller_manager', 'controller_manager')
        self.declare_parameter('hardware_component', 'FrankaHardwareInterface')
        self.declare_parameter('state_broadcaster', 'joint_state_broadcaster')
        self.declare_parameter('recovery_service', 'recover_hardware')
        self.declare_parameter('timeout_sec', 10.0)

        controller_manager = str(
            self.get_parameter('controller_manager').value
        ).rstrip('/')
        callback_group = ReentrantCallbackGroup()
        self._timeout_sec = float(self.get_parameter('timeout_sec').value)
        self._hardware_component = str(
            self.get_parameter('hardware_component').value
        )
        self._state_broadcaster = str(
            self.get_parameter('state_broadcaster').value
        )
        self._recovery_lock = threading.Lock()
        self._recovery_action = ActionClient(
            self,
            ErrorRecovery,
            str(self.get_parameter('recovery_action').value),
            callback_group=callback_group,
        )
        self._list_hardware_client = self.create_client(
            ListHardwareComponents,
            f'{controller_manager}/list_hardware_components',
            callback_group=callback_group,
        )
        self._set_hardware_client = self.create_client(
            SetHardwareComponentState,
            f'{controller_manager}/set_hardware_component_state',
            callback_group=callback_group,
        )
        self._list_controllers_client = self.create_client(
            ListControllers,
            f'{controller_manager}/list_controllers',
            callback_group=callback_group,
        )
        self._switch_controller_client = self.create_client(
            SwitchController,
            f'{controller_manager}/switch_controller',
            callback_group=callback_group,
        )
        self._recovery_service = self.create_service(
            Trigger,
            str(self.get_parameter('recovery_service').value),
            self._recover,
            callback_group=callback_group,
        )

    def _recover(
        self,
        request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        del request
        if not self._recovery_lock.acquire(blocking=False):
            response.success = False
            response.message = 'Franka recovery is already running'
            return response
        try:
            response.success, response.message = self._perform_recovery()
            return response
        finally:
            self._recovery_lock.release()

    def _perform_recovery(self) -> tuple[bool, str]:
        if not self._recover_robot_error():
            return False, 'Franka automatic error recovery failed'

        hardware_response = self._call_service(
            self._list_hardware_client,
            ListHardwareComponents.Request(),
        )
        if hardware_response is None:
            return False, 'Unable to inspect Franka hardware state'
        hardware = next(
            (
                component
                for component in hardware_response.component
                if component.name == self._hardware_component
            ),
            None,
        )
        if hardware is None:
            return False, f"Hardware component '{self._hardware_component}' not found"
        if hardware.state.id != State.PRIMARY_STATE_ACTIVE:
            request = SetHardwareComponentState.Request()
            request.name = self._hardware_component
            request.target_state.id = State.PRIMARY_STATE_ACTIVE
            request.target_state.label = 'active'
            hardware_result = self._call_service(self._set_hardware_client, request)
            if hardware_result is None or not hardware_result.ok:
                return False, 'Failed to reactivate Franka hardware component'

        controllers_response = self._call_service(
            self._list_controllers_client,
            ListControllers.Request(),
        )
        if controllers_response is None:
            return False, 'Unable to inspect controller states after recovery'
        broadcaster = next(
            (
                controller
                for controller in controllers_response.controller
                if controller.name == self._state_broadcaster
            ),
            None,
        )
        if broadcaster is None:
            return False, f"Controller '{self._state_broadcaster}' not found"
        if broadcaster.state != 'active':
            request = SwitchController.Request()
            request.activate_controllers = [self._state_broadcaster]
            request.strictness = SwitchController.Request.STRICT
            request.activate_asap = True
            request.timeout.sec = int(self._timeout_sec)
            request.timeout.nanosec = int(
                (self._timeout_sec - int(self._timeout_sec)) * 1e9
            )
            switch_result = self._call_service(self._switch_controller_client, request)
            if switch_result is None or not switch_result.ok:
                return False, 'Failed to reactivate joint-state broadcaster'

        return True, 'Franka errors cleared and hardware runtime restored'

    def _recover_robot_error(self) -> bool:
        if not self._recovery_action.wait_for_server(timeout_sec=self._timeout_sec):
            self.get_logger().error('Franka error-recovery action is unavailable')
            return False
        goal_future = self._recovery_action.send_goal_async(ErrorRecovery.Goal())
        goal_handle = self._wait_future(goal_future)
        if goal_handle is None or not goal_handle.accepted:
            return False
        result = self._wait_future(goal_handle.get_result_async())
        return result is not None and result.status == GoalStatus.STATUS_SUCCEEDED

    def _call_service(self, client: Any, request: Any) -> Any | None:
        if not client.wait_for_service(timeout_sec=self._timeout_sec):
            self.get_logger().error("Service '%s' is unavailable", client.srv_name)
            return None
        return self._wait_future(client.call_async(request))

    def _wait_future(self, future: Any) -> Any | None:
        completed = threading.Event()
        future.add_done_callback(lambda _: completed.set())
        if not completed.wait(self._timeout_sec):
            future.cancel()
            return None
        try:
            return future.result()
        except Exception as error:  # noqa: BLE001
            self.get_logger().error('Recovery request failed: %s', error)
            return None


def main(args: list[str] | None = None) -> None:
    """Run the Franka hardware recovery adapter."""
    rclpy.init(args=args)
    node = FrankaHardwareRecovery()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
