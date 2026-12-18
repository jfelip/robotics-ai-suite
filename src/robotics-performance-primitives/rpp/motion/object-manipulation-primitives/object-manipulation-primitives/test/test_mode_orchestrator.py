# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Acceptance tests of the mode orchestrator over real, isolated ROS services.

A backend node in a private ROS domain stands in for the IK ESDF switch, the action-chunk
executor, the semantic detector, the coordinator and the controller manager.
"""

import dataclasses
import json
from pathlib import Path
import sys
import threading
from types import SimpleNamespace
from uuid import uuid4

import pytest

for _ros_mod in ('rclpy', 'controller_manager_msgs', 'std_srvs'):
    pytest.importorskip(_ros_mod)

_PKG_ROOT = Path(__file__).resolve().parents[1]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

from controller_manager_msgs.msg import ControllerState  # noqa: E402
from controller_manager_msgs.srv import (  # noqa: E402
    ConfigureController, ListControllers, LoadController, SwitchController,
)
from rcl_interfaces.msg import SetParametersResult  # noqa: E402
from rclpy.callback_groups import ReentrantCallbackGroup  # noqa: E402
from rclpy.context import Context  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from std_msgs.msg import Bool  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_srvs.srv import SetBool, Trigger  # noqa: E402

from object_manipulation_primitives.mode_orchestrator import MODES, ModeOrchestrator  # noqa: E402
from object_manipulation_primitives.runtime_hooks import COMPONENTS  # noqa: E402

VELOCITY = 'arm_forward_velocity_controller'
IMPEDANCE = 'joint_impedance_controller'


def wait_result(future, timeout=5.0):
    """Wait without recursive ROS spinning; executor workers handle responses."""
    completed = threading.Event()
    future.add_done_callback(lambda _: completed.set())
    assert completed.wait(timeout), 'service response did not arrive'
    return future.result()


def set_timeouts(stack, **timeouts):
    """Replace the orchestrator's static timeouts for one test."""
    stack.hooks._params = dataclasses.replace(stack.hooks._params, **timeouts)


class Backend:
    """Fake backends: SetBool/Trigger services, feedback topics and a controller manager."""

    def __init__(self, node: Node, group) -> None:
        self.node = node
        self.root = node.get_fully_qualified_name()
        self.calls = []
        self.controller_calls = []
        self.controller_states = {
            VELOCITY: 'active', IMPEDANCE: 'inactive', 'gripper': 'active', 'broadcaster': 'active',
        }
        self.failures = set()
        self.blocks = {}
        self.entered = threading.Event()
        self.feedback = dict(ready=False, ik=False, shaping=False)
        self.joint_velocity = [0.0] * 7
        self.cancel_message = 'No operation is in progress'
        self._feedback_pubs = {
            key: node.create_publisher(Bool, f'{self.root}/{key}', 10) for key in self.feedback}
        node.create_timer(0.02, self._publish_feedback, callback_group=group)
        self._joint_pub = node.create_publisher(JointState, f'{self.root}/joint_states', 10)
        node.create_timer(0.02, self._publish_joint_states, callback_group=group)
        for operation, srv_type in (
            ('list_controllers', ListControllers), ('load_controller', LoadController),
            ('configure_controller', ConfigureController), ('switch_controller', SwitchController),
        ):
            node.create_service(
                srv_type, f'{self.root}/{operation}', self._controller(operation),
                callback_group=group)
        for name, srv_type in (
            ('esdf', SetBool), ('prepare', Trigger), ('stop', Trigger), ('cancel', Trigger),
        ):
            node.create_service(
                srv_type, f'{self.root}/{name}', self._service(name), callback_group=group)

    def _publish_joint_states(self):
        self._joint_pub.publish(JointState(
            name=[f'joint{index}' for index in range(1, 8)], velocity=list(self.joint_velocity)))

    def _publish_feedback(self):
        if 'no_feedback' not in self.failures:
            for key, publisher in self._feedback_pubs.items():
                publisher.publish(Bool(data=self.feedback[key]))

    def _block(self, name):
        if name in self.blocks:
            self.entered.set()
            self.blocks[name].wait(5.0)

    def _controller(self, operation):
        def handle(request, response):
            self.controller_calls.append((operation, request))
            self._block(operation)
            if operation == 'list_controllers':
                response.controller = [
                    ControllerState(name=name, state=state)
                    for name, state in self.controller_states.items()]
                return response
            response.ok = operation not in self.failures
            if response.ok:
                self._apply_controller(operation, request)
            return response
        return handle

    def _apply_controller(self, operation, request):
        if operation == 'load_controller':
            self.controller_states[request.name] = 'unconfigured'
        elif operation == 'configure_controller':
            self.controller_states[request.name] = 'inactive'
        elif 'ignore_switch' not in self.failures:
            for name in request.deactivate_controllers:
                self.controller_states[name] = 'inactive'
            for name in request.activate_controllers:
                self.controller_states[name] = 'active'

    def _service(self, name):
        def handle(request, response):
            self.calls.append((name, getattr(request, 'data', None)))
            self._block(name)
            response.success = name not in self.failures
            response.message = f'{name} rejected' if name in self.failures else f'{name} accepted'
            if name == 'cancel' and response.success and self.cancel_message:
                response.success = False  # The coordinator's reply when it is idle.
                response.message = self.cancel_message
            if name == 'prepare' and response.success:
                self.feedback.update(ready=True, shaping=True)
            if name == 'stop' and response.success:
                self.feedback.update(ready=False, ik=False, shaping=False)
            return response
        return handle


@pytest.fixture
def stack():
    """Start only uniquely named test nodes in a private domain, never the robot stack."""
    context = Context()
    context.init(domain_id=132)
    suffix = uuid4().hex[:10]
    group = ReentrantCallbackGroup()
    backend_node = Node(f'hook_backend_{suffix}', context=context)
    backend_node.declare_parameter('processing_enabled', False)
    backend = Backend(backend_node, group)
    probe = Node(f'hook_probe_{suffix}', context=context)
    root = backend.root
    overrides = [
        Parameter('controller_manager', value=root),
        Parameter('velocity_controller', value=VELOCITY),
        Parameter('impedance_controller', value=IMPEDANCE),
        Parameter('esdf_service', value=f'{root}/esdf'),
        Parameter('executor_prepare_service', value=f'{root}/prepare'),
        Parameter('executor_stop_service', value=f'{root}/stop'),
        Parameter('cancel_service', value=f'{root}/cancel'),
        Parameter('semantic_detector_node', value=root),
        Parameter('executor_ready_topic', value=f'{root}/ready'),
        Parameter('diff_ik_state_topic', value=f'{root}/ik'),
        Parameter('velocity_shaping_state_topic', value=f'{root}/shaping'),
        Parameter('arm_joint_state_topic', value=f'{root}/joint_states'),
        Parameter('arm_settle_timeout_s', value=0.6),
        Parameter('executor_timeout_s', value=0.6),
        Parameter('controller_timeout_s', value=0.5),
        Parameter('service_timeout_s', value=0.5),
    ]
    hooks = ModeOrchestrator(
        context=context, parameter_overrides=overrides,
        cli_args=['--ros-args', '-r', f'__node:=hook_server_{suffix}'],
    )
    executor = MultiThreadedExecutor(num_threads=12, context=context)
    for node in (backend_node, hooks, probe):
        executor.add_node(node)
    stop_spin = threading.Event()

    def spin():
        while not stop_spin.is_set():
            executor.spin_once(timeout_sec=0.1)

    thread = threading.Thread(target=spin)
    thread.start()
    clients = {
        name: probe.create_client(SetBool, f'{hooks.get_fully_qualified_name()}/{name}/set_enabled')
        for name in COMPONENTS
    }
    # Wait for discovery, so it does not count as a backend timeout.
    for client in (
        *clients.values(), hooks._esdf_client, *hooks._executor_clients.values(),
        hooks._semantic_set, hooks._semantic_get, hooks._cancel_client,
        *hooks._arm._clients.values(),
    ):
        assert client.wait_for_service(timeout_sec=3.0)

    def call(name, enabled):
        return wait_result(clients[name].call_async(SetBool.Request(data=enabled)))

    try:
        yield SimpleNamespace(
            backend=backend, hooks=hooks, probe=probe, call=call, calls=backend.calls,
            controller_calls=backend.controller_calls, states=backend.controller_states,
            failures=backend.failures, blocks=backend.blocks, entered=backend.entered,
            feedback=backend.feedback,
            processing=lambda: backend_node.get_parameter('processing_enabled').value,
        )
    finally:
        for event in backend.blocks.values():
            event.set()
        stop_spin.set()
        executor.wake()
        thread.join(timeout=6.0)
        executor.shutdown(timeout_sec=5.0)
        for node in (probe, hooks, backend_node):
            node.destroy_node()
        context.try_shutdown()


def start_mode(stack, mode):
    client = stack.probe.create_client(Trigger, f'{stack.hooks.get_fully_qualified_name()}/{mode}')
    assert client.wait_for_service(timeout_sec=2.0)
    result = wait_result(client.call_async(Trigger.Request()))
    stack.probe.destroy_client(client)
    return result


def finish_mode(stack):
    worker = stack.hooks._transition_worker
    worker.join(timeout=8)
    assert not worker.is_alive(), 'mode transition did not finish'
    return json.loads(stack.hooks._status_json())


def switches(stack):
    return [request for operation, request in stack.controller_calls
            if operation == 'switch_controller']


# Independent hooks.

def test_startup_has_no_control_side_effects_and_registers_modes(stack):
    assert stack.calls == []
    assert stack.controller_calls == []
    assert not stack.processing()
    assert all(item['result'] == 'unknown' for item in stack.hooks._status.values())
    names = {service.srv_name for service in stack.hooks.services}
    assert set(MODES) == {'joint_velocity_esdf', 'joint_velocity', 'joint_impedance'}
    assert all(any(name.endswith('/' + mode) for name in names) for mode in MODES)
    assert json.loads(stack.hooks._status_json())['mode'] == 'independent'


@pytest.mark.parametrize('component,enable,disable', [
    ('esdf', 'esdf', 'esdf'),
    ('executor', 'prepare', 'stop'),
])
def test_enable_disable_routes_only_to_selected_backend(stack, component, enable, disable):
    for enabled, operation in ((True, enable), (False, disable)):
        response = stack.call(component, enabled)
        assert response.success, response.message
        assert stack.calls[-1] == (operation, enabled if component == 'esdf' else None)
    assert len(stack.calls) == 2
    assert not stack.processing()
    result = 'accepted' if component == 'executor' else 'confirmed'
    assert stack.hooks._status[component]['result'] == result


def test_semantic_set_and_readback_do_not_touch_other_backends(stack):
    for enabled in (True, False):
        response = stack.call('semantic', enabled)
        assert response.success, response.message
        assert stack.processing() is enabled
        assert stack.hooks._status['semantic']['result'] == 'confirmed'
    assert stack.calls == []


@pytest.mark.parametrize('enabled', [True, False])
def test_duplicate_detector_providers_rejected_before_write_or_switch(stack, enabled):
    with pytest.MonkeyPatch.context() as patch:
        patch.setattr(stack.hooks, 'count_services', lambda name: 3)
        response = stack.call('semantic', enabled)
    assert not response.success
    assert '3 service providers' in response.message
    assert stack.controller_calls == []
    assert not stack.processing()
    assert stack.call('esdf', False).success


def test_semantic_readback_mismatch_reports_endpoint_and_value(stack):
    original = stack.hooks._call

    def wrong_readback(client, request, *args):
        response = original(client, request, *args)
        if client is stack.hooks._semantic_get:
            response.values[0].bool_value = False
        return response

    with pytest.MonkeyPatch.context() as patch:
        patch.setattr(stack.hooks, '_call', wrong_readback)
        response = stack.call('semantic', True)
    assert not response.success
    assert stack.hooks._semantic_get.srv_name in response.message
    assert 'requested=True' in response.message


def test_rejected_semantic_parameter_leaves_other_hooks_working(stack):
    stack.backend.node.add_on_set_parameters_callback(
        lambda parameters: SetParametersResult(successful=False, reason='detector busy'))
    result = stack.call('semantic', True)
    assert not result.success and 'detector busy' in result.message
    assert stack.call('esdf', True).success
    assert stack.hooks._status['semantic']['result'] == 'failed'


def test_backend_rejection_does_not_poison_other_components(stack):
    stack.failures.add('prepare')
    assert not stack.call('executor', True).success
    assert stack.call('esdf', False).success
    assert stack.call('semantic', True).success
    stack.failures.clear()
    assert stack.call('executor', True).success


def test_pending_activation_blocks_competing_activation_but_not_disable(stack):
    set_timeouts(stack, service_timeout_s=3.0)
    stack.blocks['prepare'] = threading.Event()
    pending = stack.hooks._make_callback('executor')
    worker = threading.Thread(
        target=pending, args=(SetBool.Request(data=True), SetBool.Response()))
    worker.start()
    assert stack.entered.wait(2.0)
    competing = stack.call('esdf', True)
    assert not competing.success and 'handoff busy' in competing.message
    assert stack.call('esdf', False).success
    duplicate = stack.call('executor', False)
    assert not duplicate.success and 'in progress' in duplicate.message
    assert ('stop', None) not in stack.calls
    stack.blocks['prepare'].set()
    worker.join(timeout=5.0)
    assert stack.hooks._status['executor']['result'] == 'accepted'


def test_response_timeout_is_indeterminate_and_other_components_continue(stack):
    stack.blocks['prepare'] = threading.Event()
    response = stack.call('executor', True)
    assert not response.success and 'timed out' in response.message
    assert stack.hooks._status['executor']['result'] == 'indeterminate'
    assert stack.call('esdf', False).success
    stack.blocks['prepare'].set()


def test_missing_backend_is_failure_not_silent_success(stack):
    stack.hooks._executor_clients[True] = stack.hooks.create_client(
        Trigger, f'/missing_{uuid4().hex}/prepare', callback_group=stack.hooks._clients_group)
    response = stack.call('executor', True)
    assert not response.success and 'controllers unchanged' in response.message
    assert stack.controller_calls == []
    assert stack.call('esdf', True).success


def test_unconfigured_endpoint_is_reported(stack):
    stack.hooks._esdf_client = None
    for enabled in (True, False):
        response = stack.call('esdf', enabled)
        assert not response.success
        assert 'esdf_service is not configured' in response.message
    assert stack.calls == []


def test_status_service_reports_last_requests_separately(stack):
    assert stack.call('esdf', False).success
    stack.failures.add('prepare')
    assert not stack.call('executor', True).success
    client = stack.probe.create_client(
        Trigger, f'{stack.hooks.get_fully_qualified_name()}/get_status')
    assert client.wait_for_service(timeout_sec=2.0)
    snapshot = json.loads(wait_result(client.call_async(Trigger.Request())).message)
    assert snapshot['mode'] == 'independent'
    assert snapshot['components']['esdf'] == {
        'requested_enabled': False, 'result': 'confirmed', 'message': 'esdf accepted'}
    assert snapshot['components']['executor']['result'] == 'failed'
    assert snapshot['components']['semantic']['result'] == 'unknown'


@pytest.mark.parametrize('component', ['esdf', 'semantic', 'executor'])
def test_activations_select_velocity_and_preserve_unrelated_controllers(stack, component):
    stack.states.update({IMPEDANCE: 'active', VELOCITY: 'inactive'})
    response = stack.call(component, True)
    assert response.success, response.message
    assert len(switches(stack)) == 1
    switch = switches(stack)[0]
    assert switch.activate_controllers == [VELOCITY]
    assert switch.deactivate_controllers == [IMPEDANCE]
    assert switch.strictness == SwitchController.Request.STRICT
    assert not switch.activate_asap
    assert stack.states['gripper'] == 'active' and stack.states['broadcaster'] == 'active'
    stack.controller_calls.clear()
    assert stack.call(component, True).success
    assert switches(stack) == []


@pytest.mark.parametrize('component', ['esdf', 'semantic', 'executor'])
def test_disables_do_not_switch_or_load_controllers(stack, component):
    assert stack.call(component, False).success
    assert stack.controller_calls == []


@pytest.mark.parametrize('failure', ['switch_controller', 'ignore_switch'])
def test_failed_or_unverified_switch_does_not_activate_backend(stack, failure):
    stack.states.update({IMPEDANCE: 'active', VELOCITY: 'inactive'})
    stack.failures.add(failure)
    result = stack.call('executor', True)
    assert not result.success
    assert stack.calls == []
    assert stack.hooks._status['executor']['result'] == 'failed'


def test_switch_timeout_is_indeterminate_without_backend_activation(stack):
    stack.states[VELOCITY] = 'inactive'
    stack.blocks['switch_controller'] = threading.Event()
    result = stack.call('executor', True)
    assert not result.success and 'timed out' in result.message
    assert stack.hooks._status['executor']['result'] == 'indeterminate'
    assert stack.calls == []
    assert stack.call('esdf', False).success
    stack.blocks['switch_controller'].set()


# Control modes.

def test_modes_complete_in_both_directions(stack):
    for mode in ('joint_velocity_esdf', 'joint_velocity', 'joint_impedance',
                 'joint_velocity_esdf'):
        assert start_mode(stack, mode).success
        status = finish_mode(stack)
        assert status['mode'] == mode, status
        spec = MODES[mode]
        assert ('esdf', spec.esdf) in stack.calls
        assert stack.processing() == spec.semantic
        assert stack.feedback['ready'] == spec.executor
        active, inactive = (IMPEDANCE, VELOCITY) if spec.impedance else (VELOCITY, IMPEDANCE)
        assert stack.states[active] == 'active' and stack.states[inactive] == 'inactive'
        assert stack.states['gripper'] == 'active'


def test_impedance_mode_loads_the_controller_and_switches_strictly(stack):
    del stack.states[IMPEDANCE]
    assert start_mode(stack, 'joint_impedance').success
    status = finish_mode(stack)
    assert status['mode'] == 'joint_impedance', status
    operations = [operation for operation, _ in stack.controller_calls]
    assert operations.index('load_controller') < operations.index('configure_controller')
    assert operations.index('configure_controller') < operations.index('switch_controller')
    switch = switches(stack)[-1]
    assert switch.activate_controllers == [IMPEDANCE]
    assert switch.deactivate_controllers == [VELOCITY]
    assert ('prepare', None) not in stack.calls
    assert stack.calls.index(('cancel', None)) < stack.calls.index(('stop', None))


def test_velocity_activation_waits_for_a_moving_arm_to_stop_and_keeps_impedance(stack):
    stack.states.update({VELOCITY: 'inactive', IMPEDANCE: 'active'})
    stack.backend.joint_velocity = [0.5] + [0.0] * 6
    assert start_mode(stack, 'joint_velocity').success
    status = finish_mode(stack)
    assert status['mode'] == 'fault'
    assert 'still moving' in status['message']
    assert stack.states[IMPEDANCE] == 'active'
    assert all(VELOCITY not in request.activate_controllers for request in switches(stack))


def test_velocity_activation_proceeds_once_the_arm_has_stopped(stack):
    stack.states.update({VELOCITY: 'inactive', IMPEDANCE: 'active'})
    stack.backend.joint_velocity = [0.5] + [0.0] * 6
    timer = threading.Timer(
        0.2, lambda: setattr(stack.backend, 'joint_velocity', [0.0] * 7))
    timer.start()
    assert start_mode(stack, 'joint_velocity').success
    status = finish_mode(stack)
    timer.join()
    assert status['mode'] == 'joint_velocity'
    assert stack.states[VELOCITY] == 'active'
    assert stack.states[IMPEDANCE] == 'inactive'


def test_esdf_rejection_blocks_the_executor_in_the_esdf_mode(stack):
    stack.failures.add('esdf')
    assert start_mode(stack, 'joint_velocity_esdf').success
    result = finish_mode(stack)
    assert result['mode'] == 'fault'
    assert ('esdf', True) in stack.calls
    assert stack.processing() is True
    assert ('prepare', None) not in stack.calls
    assert 'ESDF' in '; '.join(result['failures'])


@pytest.mark.parametrize('failure', ['stop', 'cancel', 'no_feedback'])
def test_unconfirmed_stop_configures_but_does_not_switch_controllers(stack, failure):
    stack.failures.add(failure)
    assert start_mode(stack, 'joint_impedance').success
    result = finish_mode(stack)
    assert result['mode'] == 'fault'
    assert ('esdf', False) in stack.calls
    assert not stack.processing()
    assert switches(stack) == []
    assert stack.states[VELOCITY] == 'active'
    assert 'not confirmed stopped' in result['message']


def test_cancel_of_a_running_operation_is_accepted(stack):
    stack.backend.cancel_message = ''
    assert start_mode(stack, 'joint_velocity').success
    assert finish_mode(stack)['mode'] == 'joint_velocity'
    assert stack.calls[0] == ('cancel', None)


def test_mode_blocks_manual_hooks_and_overlapping_modes(stack):
    set_timeouts(stack, service_timeout_s=3.0)
    stack.blocks['stop'] = threading.Event()
    assert start_mode(stack, 'joint_velocity_esdf').success
    assert stack.entered.wait(2.0)
    assert not start_mode(stack, 'joint_impedance').success
    assert not stack.call('esdf', False).success
    stack.blocks['stop'].set()
    assert finish_mode(stack)['mode'] == 'joint_velocity_esdf'
