# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Strict, verified handoffs between the arm's joint velocity and joint impedance controllers."""

import math
import threading
import time
from collections.abc import Callable
from typing import Any

from controller_manager_msgs.srv import (
    ConfigureController,
    ListControllers,
    LoadController,
    SwitchController,
)
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

# Same as the velocity controller's activation_velocity_tolerance: it refuses to activate
# while any joint is faster than this.
SETTLE_VELOCITY_TOLERANCE = 0.01
# A joint state older than this does not prove that the arm is still.
JOINT_STATE_MAX_AGE_S = 0.5
SETTLE_POLL_S = 0.05


class ArmControllerHandoff:
    """Switch only the configured controller pair; the gripper and broadcasters are untouched."""

    def __init__(
        self,
        node: Node,
        call: Callable[[Any, Any, float], Any],
        callback_group: Any,
        *,
        controller_manager: str,
        velocity_controller: str,
        impedance_controller: str,
        call_timeout_s: float,
        switch_timeout_s: float,
        joint_state_topic: str,
        settle_timeout_s: float,
    ) -> None:
        """Create the controller-manager clients without changing any controller state.

        Args:
            node: Node that owns the clients.
            call: Bounded service call ``call(client, request, timeout_s)``.
            callback_group: Callback group of the clients.
            controller_manager: Controller manager node name.
            velocity_controller: Joint velocity controller name.
            impedance_controller: Joint impedance controller name.
            call_timeout_s: Timeout of each controller-manager call.
            switch_timeout_s: Switch timeout passed to the controller manager.
            joint_state_topic: Joint states of the arm, used to wait for it to stop.
            settle_timeout_s: How long an activation of the velocity controller waits for
                the arm to stop before it is refused.
        """
        if not velocity_controller or not impedance_controller or (
            velocity_controller == impedance_controller
        ):
            raise ValueError('velocity_controller and impedance_controller must be distinct names')
        self.velocity = velocity_controller
        self.impedance = impedance_controller
        self._call = call
        self._call_timeout_s = call_timeout_s
        self._switch_timeout_s = switch_timeout_s
        self._settle_timeout_s = settle_timeout_s
        self._joint_velocities: tuple[float, tuple[float, ...]] | None = None
        self._joint_velocities_lock = threading.Lock()
        manager = controller_manager.rstrip('/')
        self._clients = {
            name: node.create_client(srv_type, f'{manager}/{name}', callback_group=callback_group)
            for name, srv_type in (
                ('list_controllers', ListControllers), ('load_controller', LoadController),
                ('configure_controller', ConfigureController),
                ('switch_controller', SwitchController),
            )
        }
        node.create_subscription(
            JointState, joint_state_topic, self._on_joint_state, qos_profile_sensor_data,
            callback_group=callback_group)

    def _on_joint_state(self, message: JointState) -> None:
        with self._joint_velocities_lock:
            self._joint_velocities = (time.monotonic(), tuple(message.velocity))

    def wait_settled(self) -> None:
        """Return once every joint is slower than the guard's tolerance, or raise after the timeout.

        The impedance hold keeps the arm under control while this waits, so a timeout leaves the
        impedance controller active instead of releasing the arm.
        """
        deadline = time.monotonic() + self._settle_timeout_s
        while True:
            with self._joint_velocities_lock:
                sample = self._joint_velocities
            if sample is not None:
                stamp, velocities = sample
                if (time.monotonic() - stamp <= JOINT_STATE_MAX_AGE_S and velocities
                        and all(math.isfinite(v) and abs(v) <= SETTLE_VELOCITY_TOLERANCE
                                for v in velocities)):
                    return
            if time.monotonic() >= deadline:
                raise RuntimeError(
                    f'Arm is still moving after {self._settle_timeout_s:.1f} s; '
                    f'{self.velocity} is not activated')
            time.sleep(SETTLE_POLL_S)

    def states(self) -> dict[str, str]:
        """Read the lifecycle state of every controller from the controller manager."""
        result = self._request('list_controllers', ListControllers.Request())
        return {controller.name: controller.state for controller in result.controller}

    def prepare(self, target: str) -> dict[str, str]:
        """Load and configure ``target`` without activating it; return the states."""
        self._other(target)
        states = self.states()
        if target not in states:
            if not self._request('load_controller', LoadController.Request(name=target)).ok:
                raise RuntimeError(
                    f'Could not load {target}; check its type and plugin in the controller manager')
            states = self.states()
        if states.get(target) == 'unconfigured':
            if not self._request(
                'configure_controller', ConfigureController.Request(name=target)
            ).ok:
                raise RuntimeError(f'Could not configure {target}')
            states = self.states()
        if states.get(target) not in ('inactive', 'active'):
            raise RuntimeError(f'{target} has unsupported lifecycle state: {states.get(target)}')
        return states

    def select(self, target: str) -> str:
        """Activate ``target`` and deactivate the other controller with one strict switch."""
        states = self.prepare(target)
        other = self._other(target)
        activate = [] if states[target] == 'active' else [target]
        deactivate = [other] if states.get(other) == 'active' else []
        if activate and target == self.velocity:
            self.wait_settled()
        if activate or deactivate:
            request = SwitchController.Request(
                activate_controllers=activate,
                deactivate_controllers=deactivate,
                strictness=SwitchController.Request.STRICT,
                activate_asap=False,
                timeout=Duration(seconds=self._switch_timeout_s).to_msg(),
            )
            if not self._request('switch_controller', request).ok:
                raise RuntimeError(
                    f'Controller switch rejected: activate={activate}, stop={deactivate}')
        return self.verify(target)

    def verify(self, target: str) -> str:
        """Check that ``target`` is active and the other controller is not."""
        states = self.states()
        other = self._other(target)
        if states.get(target) != 'active' or states.get(other) == 'active':
            raise RuntimeError(
                f'Controller handoff not verified: {target}={states.get(target, "missing")}, '
                f'{other}={states.get(other, "not loaded")}')
        return f'{target}=active, {other}={states.get(other, "not loaded")}'

    def _request(self, operation: str, request: Any) -> Any:
        return self._call(self._clients[operation], request, self._call_timeout_s)

    def _other(self, target: str) -> str:
        if target == self.velocity:
            return self.impedance
        if target == self.impedance:
            return self.velocity
        raise ValueError(f'Controller outside the managed arm pair: {target}')
