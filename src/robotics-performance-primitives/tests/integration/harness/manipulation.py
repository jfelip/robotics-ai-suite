# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Mode orchestrator, manipulation coordinator and VLA runtime, as the tests drive them."""

import json
import time
from typing import Any, Dict, Optional, Tuple


def trigger(ros: Any, name: str, timeout: float = 30.0) -> Tuple[bool, str]:
    """Call a std_srvs/Trigger service: (success, message)."""
    from std_srvs.srv import Trigger  # noqa: PLC0415
    response = ros.call(Trigger, name, Trigger.Request(), timeout)
    return bool(response.success), str(response.message)


class Modes:
    """The mode orchestrator: joint_velocity_esdf, joint_velocity, joint_impedance."""

    def __init__(self, ros: Any, node: str = '/mode_orchestrator') -> None:
        self.ros, self.node = ros, node

    def status(self) -> Dict[str, Any]:
        """The orchestrator's status JSON."""
        ok, message = trigger(self.ros, f'{self.node}/get_status')
        return json.loads(message) if ok else {}

    def switch(self, mode: str, timeout: float = 60.0) -> Dict[str, Any]:
        """Request a mode and wait for it; raise RuntimeError on refusal or fault."""
        current = self.status()
        if current.get('mode') == mode and not current.get('transitioning'):
            return current
        ok, message = trigger(self.ros, f'{self.node}/{mode}')
        if not ok:
            raise RuntimeError(f'mode {mode} refused: {message}')
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            status = self.status()
            if not status.get('transitioning'):
                if status.get('mode') == mode:
                    return status
                if status.get('mode') == 'fault':
                    raise RuntimeError(f'mode {mode} faulted: {status}')
            time.sleep(0.5)
        raise TimeoutError(f'mode {mode} not reached in {timeout} s: {self.status()}')


class Coordinator:
    """The manipulation coordinator's pick, place and home operations."""

    def __init__(self, ros: Any, node: str = '/manipulation_coordinator') -> None:
        self.ros, self.node = ros, node

    def state(self) -> Tuple[str, str]:
        """(operation_state, status_message)."""
        return (str(self.ros.get_parameter(self.node, 'operation_state')),
                str(self.ros.get_parameter(self.node, 'status_message')))

    def request(self, object_id: Optional[str] = None, area: Optional[str] = None) -> None:
        """Select the object and the placement area of the next operations."""
        if object_id is not None:
            self.ros.set_parameter(self.node, 'requested_object_id', object_id)
        if area is not None:
            self.ros.set_parameter(self.node, 'requested_placement_area', area)

    def operate(self, operation: str, done_state: str, timeout: float) -> Dict[str, Any]:
        """Start pick, place or home and wait for done_state.

        Returns:
            ``accepted``, ``message``, ``state``, ``status`` and ``duration_s``; the
            final state is ``FAILED`` or the last state seen when it does not finish.
        """
        start = time.monotonic()
        ok, message = trigger(self.ros, f'{self.node}/{operation}')
        result = {'accepted': ok, 'message': message, 'state': '', 'status': ''}
        if ok:
            deadline = start + timeout
            time.sleep(0.5)
            while time.monotonic() < deadline:
                state, status = self.state()
                result.update(state=state, status=status)
                if state == done_state or 'fail' in status.lower() or state == 'FAILED':
                    break
                time.sleep(0.5)
        result['duration_s'] = time.monotonic() - start
        return result

    def cancel(self) -> None:
        """Cancel whatever runs."""
        trigger(self.ros, f'{self.node}/cancel')


class Vla:
    """The VLA leader runtime's start, stop and status services."""

    def __init__(self, ros: Any, node: str = '/fr3_vla_pi05_leader') -> None:
        self.ros, self.node = ros, node

    def status(self) -> Dict[str, Any]:
        """The runtime's status JSON (state, event, errors)."""
        ok, message = trigger(self.ros, f'{self.node}/get_status')
        return json.loads(message) if ok else {}

    def wait_state(self, states: Tuple[str, ...], timeout: float) -> Dict[str, Any]:
        """Poll until the state is one of states; the last status."""
        deadline = time.monotonic() + timeout
        status = self.status()
        while status.get('state') not in states and time.monotonic() < deadline:
            time.sleep(2.0)
            status = self.status()
        return status

    def start(self) -> Tuple[bool, str]:
        """Start inference (homes first, then engages the impedance controller)."""
        return trigger(self.ros, f'{self.node}/start_inference', timeout=60.0)

    def stop(self, timeout: float = 60.0) -> Dict[str, Any]:
        """Stop inference and wait until the runtime is idle again."""
        trigger(self.ros, f'{self.node}/stop_inference')
        return self.wait_state(('idle', 'fault'), timeout)
