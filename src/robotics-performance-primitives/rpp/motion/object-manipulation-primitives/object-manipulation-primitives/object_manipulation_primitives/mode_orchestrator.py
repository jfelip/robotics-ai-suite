#!/usr/bin/env python3
# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Compose the runtime hooks into mutually exclusive control modes."""

from __future__ import annotations

import threading
import time
from collections.abc import Callable
from dataclasses import dataclass
from typing import Any

import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from object_manipulation_primitives.runtime_hooks import RuntimeHooks

# Feedback samples older than this do not confirm an executor transition.
FEEDBACK_MAX_AGE_S = 1.0


@dataclass(frozen=True)
class ControlMode:
    """Arm controller, IK ESDF constraint and semantic processing of one mode."""

    impedance: bool
    esdf: bool
    semantic: bool

    @property
    def executor(self) -> bool:
        """Whether the action-chunk executor runs: only with the velocity controller."""
        return not self.impedance


MODES = {
    'joint_velocity_esdf': ControlMode(impedance=False, esdf=True, semantic=True),
    'joint_velocity': ControlMode(impedance=False, esdf=False, semantic=True),
    'joint_impedance': ControlMode(impedance=True, esdf=False, semantic=False),
}


class ModeOrchestrator(RuntimeHooks):
    """Switch between the control modes; the independent hooks stay available.

    ``~/<mode>`` (``std_srvs/Trigger``) accepts a transition and returns at once.
    The transition cancels the coordinator, stops the executor, sets the ESDF
    constraint and semantic processing, switches the arm controller and, in the
    velocity modes, prepares the executor. Completion is reported on
    ``~/status``, ``~/active_mode`` and ``~/get_status``; a partial transition
    ends in the ``fault`` mode.
    """

    def __init__(self, **kwargs: Any) -> None:
        """Create the mode services and the executor feedback subscriptions."""
        super().__init__(**kwargs)
        params = self._params
        self._cancel_client = self._client(Trigger, params.cancel_service)
        self._feedback_condition = threading.Condition()
        self._feedback: dict[str, tuple[bool, float]] = {}
        self._transition_worker: threading.Thread | None = None
        self._feedback_topics = {
            key: topic for key, topic in (
                ('ready', params.executor_ready_topic),
                ('ik', params.diff_ik_state_topic),
                ('shaping', params.velocity_shaping_state_topic),
            ) if topic
        }
        for key, topic in self._feedback_topics.items():
            self.create_subscription(
                Bool, topic, lambda message, k=key: self._receive_feedback(k, message), 10,
                callback_group=self._clients_group)
        for mode in MODES:
            self.create_service(
                Trigger, f'~/{mode}', self._make_mode_callback(mode),
                callback_group=self._hooks_group)
        self.get_logger().info('Independent hooks and control modes ready')

    def _receive_feedback(self, key: str, message: Bool) -> None:
        with self._feedback_condition:
            self._feedback[key] = (bool(message.data), time.monotonic())
            self._feedback_condition.notify_all()

    def _required_feedback(self, enabled: bool) -> dict[str, bool]:
        """Return the fresh feedback values that confirm an executor transition."""
        required = (
            {'ready': True, 'shaping': True} if enabled
            else {'ready': False, 'shaping': False, 'ik': False})
        return {key: value for key, value in required.items() if key in self._feedback_topics}

    def _feedback_matches(self, required: dict[str, bool], since: float) -> bool:
        now = time.monotonic()
        return all(
            key in self._feedback and self._feedback[key][0] == value
            and self._feedback[key][1] >= since
            and now - self._feedback[key][1] < FEEDBACK_MAX_AGE_S
            for key, value in required.items())

    def _wait_executor(self, required: dict[str, bool], since: float) -> None:
        deadline = time.monotonic() + self._params.executor_timeout_s
        with self._feedback_condition:
            while not self._feedback_matches(required, since):
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError(f'Executor feedback did not converge to {required}')
                self._feedback_condition.wait(min(remaining, 0.1))

    def _executor_transition(self, enabled: bool) -> None:
        """Prepare or stop the executor and wait for fresh provider feedback."""
        since = time.monotonic()
        self._execute_component('executor', enabled)
        required = self._required_feedback(enabled)
        if not required:
            return
        try:
            self._wait_executor(required, since)
        except TimeoutError as error:
            self._record('executor', enabled, 'indeterminate', str(error))
            raise
        self._record('executor', enabled, 'confirmed',
                     'Fresh ready/provider feedback verified; controllers not released on stop')

    def _make_mode_callback(self, mode: str) -> Callable:
        def callback(request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
            with self._status_lock:
                if self._transitioning or self._manual_requests:
                    response.success = False
                    response.message = 'A mode transition or individual hook is in progress'
                    return response
                self._transitioning = True
                self._requested_mode = mode
                self._mode_message = f'Switching to {mode}'
                self._mode_errors = []
            self._publish_status()
            self._transition_worker = threading.Thread(
                target=self._run_transition, args=(mode,), name='control-mode-transition',
                daemon=True)
            self._transition_worker.start()
            response.success = True
            response.message = f'Transition to {mode} accepted; completion is on status/active_mode'
            return response
        return callback

    def _cancel_manipulation(self) -> None:
        if self._cancel_client is None or not self._cancel_client.wait_for_service(
            timeout_sec=0.2
        ):
            return  # The hooks work without a coordinator.
        result = self._call(self._cancel_client, Trigger.Request())
        if not result.success and result.message != 'No operation is in progress':
            raise RuntimeError(result.message or 'Manipulation cancel rejected')

    def _run_transition(self, mode: str) -> None:
        """Stop the command sources, configure the mode, then enable motion."""
        spec = MODES[mode]
        errors: list[str] = []

        def attempt(label: str, operation: Callable[[], Any]) -> bool:
            try:
                operation()
                return True
            except Exception as error:
                errors.append(f'{label}: {error}')
                self.get_logger().error(f'{label} failed: {error}')
                return False

        try:
            # Configuration steps still run when a stop fails; motion does not.
            stopped = attempt('cancel manipulation', self._cancel_manipulation)
            stopped = attempt(
                'stop executor', lambda: self._executor_transition(False)) and stopped
            esdf_ok = attempt(
                'configure IK ESDF', lambda: self._execute_component('esdf', spec.esdf))
            attempt('configure semantic processing',
                    lambda: self._execute_component('semantic', spec.semantic))
            if stopped:
                self._enable_motion(spec, esdf_ok, attempt, errors)
            else:
                errors.append('Controller switch skipped: command sources not confirmed stopped')
        except Exception as error:
            errors.append(f'Unexpected transition failure: {error}')
        finally:
            with self._status_lock:
                self._active_mode = 'fault' if errors else mode
                self._mode_errors = errors
                self._mode_message = '; '.join(errors) if errors else f'{mode} active'
                self._transitioning = False
            self._publish_status()

    def _enable_motion(
        self, spec: ControlMode, esdf_ok: bool, attempt: Callable, errors: list[str]
    ) -> None:
        target = self._arm.impedance if spec.impedance else self._arm.velocity
        if not attempt(f'select {target}', lambda: self._arm.select(target)):
            return
        if not spec.executor:
            return
        if spec.esdf and not esdf_ok:
            errors.append('Executor activation skipped: required ESDF service failed')
            return
        attempt('prepare executor and verify ready', lambda: self._executor_transition(True))


def main(args: list[str] | None = None) -> None:
    """Run the orchestrator with spare workers for service responses and feedback."""
    rclpy.init(args=args)
    node = ModeOrchestrator()
    executor = MultiThreadedExecutor(num_threads=8)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
