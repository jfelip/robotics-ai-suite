# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Arm controller handoff through the ros2_control controller manager."""

from __future__ import annotations

import time

from controller_manager_msgs.srv import ConfigureController, ListControllers, SwitchController

from fr3_vla.pi05.service_calls import wait_for_future


class ControllerSwitchingMixin:
    """Switch between the joint impedance (leader) and the velocity (homing) controller."""

    def _init_controllers(self, cfg: dict) -> None:
        self._controller_manager = str(cfg["controller_manager"])
        self._teleop_controller = str(cfg["teleop_controller"])
        self._velocity_controller = str(cfg["velocity_controller"])
        self._list_controllers_client = self.create_client(
            ListControllers, f"{self._controller_manager}/list_controllers"
        )
        self._switch_controllers_client = self.create_client(
            SwitchController, f"{self._controller_manager}/switch_controller"
        )
        self._configure_controller_client = self.create_client(
            ConfigureController, f"{self._controller_manager}/configure_controller"
        )

    def engage(self) -> bool:
        """Activate the joint impedance controller that follows the leader target."""
        return self._switch_controllers(self._teleop_controller, self._velocity_controller)

    def disengage(self) -> bool:
        """Hand the arm back to the velocity controller (zero-velocity hold)."""
        return self._switch_controllers(self._velocity_controller, self._teleop_controller)

    def _call_controller_service(self, client, request, timeout_s: float = 5.0):
        if not client.wait_for_service(timeout_sec=timeout_s):
            return None
        future = client.call_async(request)
        return future.result() if wait_for_future(future, timeout_s, 0.005) else None

    def _controller_states(self) -> dict[str, str] | None:
        response = self._call_controller_service(
            self._list_controllers_client, ListControllers.Request()
        )
        if response is None:
            return None
        return {controller.name: controller.state for controller in response.controller}

    def _switch_controllers(self, activate: str, deactivate: str | None = None) -> bool:
        states = self._controller_states()
        if states is None:
            self.get_logger().error("Controller manager list_controllers service unavailable")
            return False
        activate_state = states.get(activate)
        deactivate_active = deactivate is not None and states.get(deactivate) == "active"
        if activate_state == "active" and not deactivate_active:
            return True
        # A prior STRICT-switch activation failure (e.g. the velocity-shaping guard
        # rejecting a moving joint) drops the controller all the way to
        # 'unconfigured'. switch_controller cannot bring it back from there; every
        # retry would otherwise fail immediately with an unrelated "needs to be
        # configured" error instead of the original rejection reason.
        if activate_state == "unconfigured" and not self._configure_controller(activate):
            return False
        if not self._request_switch(activate, deactivate if deactivate_active else None):
            return False
        return self._wait_for_switch(activate, deactivate)

    def _configure_controller(self, name: str) -> bool:
        request = ConfigureController.Request()
        request.name = name
        response = self._call_controller_service(
            self._configure_controller_client, request, timeout_s=5.0
        )
        if response is None or not response.ok:
            self.get_logger().error(
                f"Could not reconfigure controller '{name}' out of 'unconfigured' state"
            )
            return False
        return True

    def _request_switch(self, activate: str, deactivate: str | None) -> bool:
        request = SwitchController.Request()
        request.activate_controllers = [activate]
        if deactivate is not None:
            request.deactivate_controllers = [deactivate]
        request.strictness = SwitchController.Request.STRICT
        request.activate_asap = True
        response = self._call_controller_service(
            self._switch_controllers_client, request, timeout_s=30.0
        )
        if response is None or not response.ok:
            detail = "no response" if response is None else "controller switch rejected"
            self.get_logger().error(detail)
            return False
        return True

    def _wait_for_switch(self, activate: str, deactivate: str | None) -> bool:
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            states = self._controller_states()
            if states is not None and states.get(activate) == "active" and (
                deactivate is None or states.get(deactivate) != "active"
            ):
                return True
            time.sleep(0.02)
        self.get_logger().error(
            f"Controller switch did not reach {activate}=active"
            + ("" if deactivate is None else f", {deactivate}=inactive")
        )
        return False
