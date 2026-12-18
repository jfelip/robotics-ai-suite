# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Independent runtime hooks shared by manual requests and control-mode transitions."""

from __future__ import annotations

import json
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass, fields
from typing import Any

from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from object_manipulation_primitives.controller_handoff import ArmControllerHandoff

COMPONENTS = ('esdf', 'executor', 'semantic')
STATUS_QOS = QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


@dataclass(frozen=True)
class OrchestratorParameters:
    """Static orchestrator configuration. Field defaults are the declared ROS defaults.

    Defaults are robot neutral: the controller manager and controller names are
    generic and the robot-specific endpoints are empty, so each robot sets them in
    its parameter file (``config/mode_orchestrator.yaml`` is the Panda UMI
    reference). An empty endpoint disables what depends on it.
    """

    controller_manager: str = '/controller_manager'
    velocity_controller: str = 'joint_velocity_controller'
    impedance_controller: str = 'joint_impedance_controller'
    esdf_service: str = ''
    executor_prepare_service: str = '/action_chunk_executor/prepare'
    executor_stop_service: str = '/action_chunk_executor/stop'
    executor_ready_topic: str = '/action_chunk_executor/ready'
    diff_ik_state_topic: str = ''
    velocity_shaping_state_topic: str = ''
    semantic_detector_node: str = '/semantic_vision_infer'
    cancel_service: str = '/manipulation_coordinator/cancel'
    controller_timeout_s: float = 5.0
    controller_switch_timeout_s: float = 2.0
    arm_joint_state_topic: str = '/panda_umi/joint_states'
    arm_settle_timeout_s: float = 30.0
    service_timeout_s: float = 3.0
    executor_timeout_s: float = 10.0

    @classmethod
    def declare(cls, node: Node) -> OrchestratorParameters:
        """Declare every parameter on ``node`` and return the validated values."""
        values = {}
        for field in fields(cls):
            node.declare_parameter(field.name, field.default)
            values[field.name] = type(field.default)(node.get_parameter(field.name).value)
        parameters = cls(**values)
        for field in fields(cls):
            if field.name.endswith('_s') and getattr(parameters, field.name) <= 0.0:
                raise ValueError(f"parameter '{field.name}' must be > 0")
        return parameters


class RuntimeHooks(Node):
    """Expose one ``SetBool`` hook per component with bounded backend calls.

    ``~/<component>/set_enabled`` enables or disables ``esdf`` (the IK ESDF
    constraint), ``executor`` (the action-chunk executor) or ``semantic`` (the
    semantic detector's ``processing_enabled``). An enable request first selects
    the joint velocity controller. ``~/get_status`` and the transient-local
    ``~/status`` report the last request of each component as JSON.
    """

    def __init__(self, **kwargs: Any) -> None:
        """Create the backend clients and the hook services without calling any backend."""
        super().__init__('mode_orchestrator', **kwargs)
        self._params = OrchestratorParameters.declare(self)
        params = self._params
        self._hooks_group = ReentrantCallbackGroup()
        self._clients_group = ReentrantCallbackGroup()
        self._component_locks = {name: threading.Lock() for name in COMPONENTS}
        self._handoff_lock = threading.Lock()
        self._status_lock = threading.RLock()
        self._manual_requests = 0
        self._transitioning = False
        self._active_mode = 'independent'
        self._requested_mode: str | None = None
        self._mode_message = 'Independent hooks ready'
        self._mode_errors: list[str] = []
        self._status = {
            name: {'requested_enabled': None, 'result': 'unknown', 'message': 'Not requested'}
            for name in COMPONENTS
        }
        self._esdf_client = self._client(SetBool, params.esdf_service)
        self._executor_clients = {
            True: self._client(Trigger, params.executor_prepare_service),
            False: self._client(Trigger, params.executor_stop_service),
        }
        detector = params.semantic_detector_node.rstrip('/')
        self._semantic_set = self._client(
            SetParameters, f'{detector}/set_parameters' if detector else '')
        self._semantic_get = self._client(
            GetParameters, f'{detector}/get_parameters' if detector else '')
        self._arm = ArmControllerHandoff(
            self, self._call, self._clients_group,
            controller_manager=params.controller_manager,
            velocity_controller=params.velocity_controller,
            impedance_controller=params.impedance_controller,
            call_timeout_s=params.controller_timeout_s,
            switch_timeout_s=params.controller_switch_timeout_s,
            joint_state_topic=params.arm_joint_state_topic,
            settle_timeout_s=params.arm_settle_timeout_s,
        )
        self._actions = {
            'esdf': self._set_esdf, 'executor': self._set_executor, 'semantic': self._set_semantic,
        }
        self._status_pub = self.create_publisher(String, '~/status', STATUS_QOS)
        self._active_mode_pub = self.create_publisher(String, '~/active_mode', STATUS_QOS)
        for name in COMPONENTS:
            self.create_service(
                SetBool, f'~/{name}/set_enabled', self._make_callback(name),
                callback_group=self._hooks_group)
        self.create_service(
            Trigger, '~/get_status', self._get_status, callback_group=self._clients_group)
        self._publish_status()

    def _client(self, service_type: Any, name: str) -> Any:
        if not name:
            return None
        return self.create_client(service_type, name, callback_group=self._clients_group)

    def _make_callback(self, component: str) -> Callable:
        def callback(request: SetBool.Request, response: SetBool.Response) -> SetBool.Response:
            with self._status_lock:
                if self._transitioning:
                    response.success = False
                    response.message = 'A mode transition is in progress'
                    return response
                self._manual_requests += 1
            try:
                result, message = self._run_hook(component, bool(request.data))
                response.success = True
                response.message = f'{component}: {result}: {message}'
            except Exception as error:
                response.success = False
                response.message = f'{component}: {error}'
            finally:
                with self._status_lock:
                    self._manual_requests -= 1
            return response
        return callback

    def _run_hook(self, component: str, enabled: bool) -> tuple[str, str]:
        """Serialize requests per component and hold the handoff lock while switching."""
        lock = self._component_locks[component]
        if not lock.acquire(blocking=False):
            raise RuntimeError('another request is in progress')
        try:
            needs_handoff = enabled or component == 'executor'
            if needs_handoff and not self._handoff_lock.acquire(blocking=False):
                raise RuntimeError('controller handoff busy; retry after current request')
            try:
                self._active_mode = 'independent'
                return self._execute_component(component, enabled, handoff=True)
            finally:
                if needs_handoff:
                    self._handoff_lock.release()
        finally:
            lock.release()

    def _execute_component(
        self, component: str, enabled: bool, handoff: bool = False
    ) -> tuple[str, str]:
        """Call one backend; with ``handoff``, select the velocity controller first."""
        self._record(component, enabled, 'pending', 'Waiting for backend acknowledgement')
        try:
            if enabled and handoff:
                self._check_activation_backend(component)
                self._arm.select(self._arm.velocity)
            result, message = self._actions[component](enabled)
            if enabled and handoff:
                message += '; controller verified: ' + self._arm.verify(self._arm.velocity)
            self._record(component, enabled, result, message)
            return result, message
        except Exception as error:
            self._record(
                component, enabled,
                'indeterminate' if isinstance(error, TimeoutError) else 'failed', str(error))
            raise

    def _check_activation_backend(self, component: str) -> None:
        clients = {
            'esdf': [('esdf_service', self._esdf_client)],
            'executor': [('executor_prepare_service', self._executor_clients[True])],
            'semantic': [('semantic_detector_node', self._semantic_set),
                         ('semantic_detector_node', self._semantic_get)],
        }[component]
        for parameter, client in clients:
            self._require(client, parameter)
            if not client.wait_for_service(timeout_sec=self._params.service_timeout_s):
                raise RuntimeError(f'{client.srv_name} unavailable; controllers unchanged')
        if component == 'semantic':
            self._check_semantic_providers()

    @staticmethod
    def _require(client: Any, parameter: str) -> Any:
        if client is None:
            raise RuntimeError(f'{parameter} is not configured')
        return client

    def _call(self, client: Any, request: Any, timeout_s: float | None = None) -> Any:
        """Call a service and wait at most ``timeout_s`` (the service timeout by default)."""
        timeout = timeout_s or self._params.service_timeout_s
        deadline = time.monotonic() + timeout
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f'{client.srv_name} unavailable; no request sent')
        future = client.call_async(request)
        completed = threading.Event()
        future.add_done_callback(lambda _: completed.set())
        completed.wait(max(0.0, deadline - time.monotonic()))
        if not future.done():
            client.remove_pending_request(future)
            future.cancel()
            raise TimeoutError(f'{client.srv_name} timed out; backend may still complete')
        result = future.result()
        if result is None:
            raise RuntimeError(f'{client.srv_name} returned no response')
        return result

    def _set_esdf(self, enabled: bool) -> tuple[str, str]:
        # The IK's SetBool handler is the operation; field freshness is a separate IK guard.
        client = self._require(self._esdf_client, 'esdf_service')
        result = self._call(client, SetBool.Request(data=enabled))
        if not result.success:
            raise RuntimeError(result.message or 'IK rejected the ESDF configuration')
        return 'confirmed', result.message or f'IK applied ESDF enabled={enabled}'

    def _set_executor(self, enabled: bool) -> tuple[str, str]:
        parameter = 'executor_prepare_service' if enabled else 'executor_stop_service'
        client = self._require(self._executor_clients[enabled], parameter)
        result = self._call(client, Trigger.Request())
        if not result.success:
            raise RuntimeError(result.message or 'Executor rejected request')
        return 'accepted', result.message

    def _check_semantic_providers(self) -> None:
        """Reject ambiguous parameter endpoints instead of trusting a random node."""
        for client in (self._semantic_set, self._semantic_get):
            count = self.count_services(client.srv_name)
            if count > 1:
                raise RuntimeError(
                    f'{client.srv_name} has {count} service providers; duplicate detector '
                    'nodes make parameter control ambiguous. Stop the extra nodes or use '
                    'a unique semantic_detector_node.')

    def _set_semantic(self, enabled: bool) -> tuple[str, str]:
        set_client = self._require(self._semantic_set, 'semantic_detector_node')
        self._check_semantic_providers()
        parameter = Parameter('processing_enabled', value=enabled).to_parameter_msg()
        result = self._call(set_client, SetParameters.Request(parameters=[parameter]))
        if len(result.results) != 1 or not result.results[0].successful:
            reason = result.results[0].reason if result.results else 'empty response'
            raise RuntimeError(f'processing_enabled rejected: {reason}')
        self._check_semantic_providers()
        self._verify_semantic(enabled)
        return 'confirmed', f'processing_enabled={enabled}; detector only, fusion unchanged'

    def _verify_semantic(self, enabled: bool) -> None:
        readback = self._call(
            self._semantic_get, GetParameters.Request(names=['processing_enabled']))
        self._check_semantic_providers()
        values = readback.values
        if (len(values) != 1 or values[0].type != Parameter.Type.BOOL.value
                or values[0].bool_value != enabled):
            observed = [{'type': value.type, 'bool_value': value.bool_value} for value in values]
            raise RuntimeError(
                f'processing_enabled read-back mismatch from {self._semantic_get.srv_name}: '
                f'requested={enabled}, received={observed}')

    def _record(self, component: str, enabled: bool, result: str, message: str) -> None:
        with self._status_lock:
            self._status[component] = {
                'requested_enabled': enabled, 'result': result, 'message': message}
        self._publish_status()

    def _status_json(self) -> str:
        with self._status_lock:
            return json.dumps({
                'mode': self._active_mode, 'requested_mode': self._requested_mode,
                'transitioning': self._transitioning, 'message': self._mode_message,
                'failures': self._mode_errors, 'components': self._status}, sort_keys=True)

    def _publish_status(self) -> None:
        self._status_pub.publish(String(data=self._status_json()))
        self._active_mode_pub.publish(String(data=self._active_mode))

    def _get_status(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        response.success = True
        response.message = self._status_json()
        return response
