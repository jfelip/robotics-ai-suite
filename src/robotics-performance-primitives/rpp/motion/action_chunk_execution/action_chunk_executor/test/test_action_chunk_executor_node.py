# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Acceptance tests of the executor node: real AST-extracted methods, fake ROS type deps.

These are not ROS/DDS integration tests. The real execution core, callback
bodies, locks, and publishers' dispatch methods run without constructing a ROS
node. Only static node initialization is extracted; parameter/ROS setup is
replaced by fixture state. No process-global ROS import stubs are installed.
The controller switcher tests scope their import stubs, so both run in one session.
"""

import ast
import copy
from concurrent.futures import Future
import math
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

_PKG_ROOT = Path(__file__).resolve().parents[1]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

import action_chunk_executor  # noqa: E402
from action_chunk_executor.action_executor import ActionExecutor  # noqa: E402

SOURCE = Path(action_chunk_executor.__file__).resolve().parent


MODES = ('cartesian_delta_pose', 'task_space_twist', 'joint_velocity')


class TwistStamped:
    """Provide only the fields touched by the real twist publishers."""

    def __init__(self):
        self.header = SimpleNamespace()
        self.twist = SimpleNamespace(
            linear=SimpleNamespace(x=0.0, y=0.0, z=0.0),
            angular=SimpleNamespace(x=0.0, y=0.0, z=0.0),
        )


def extract_class(filename, name, init_fields=None):
    """Compile unchanged production methods with local fake ROS types."""
    path = SOURCE / filename
    tree = ast.parse(path.read_text(), filename=str(path))
    cls = next(item for item in tree.body if isinstance(item, ast.ClassDef)
               and item.name == name)
    if init_fields is not None:
        initializer = next(item for item in cls.body if isinstance(item, ast.FunctionDef)
                           and item.name == '__init__')
        initializer.body = [
            item for item in initializer.body
            if isinstance(item, (ast.Assign, ast.AnnAssign))
            and isinstance(target := (item.targets[0] if isinstance(item, ast.Assign)
                                      else item.target), ast.Attribute)
            and target.attr in init_fields
        ]
    module = ast.Module(body=[
        ast.ImportFrom(module='__future__', names=[ast.alias(name='annotations')], level=0),
        cls,
    ], type_ignores=[])
    namespace = {
        'Node': object, 'threading': threading, 'time': time, 'math': math,
        'copy': copy, 'np': np, 'ActionExecutor': ActionExecutor,
        'Bool': SimpleNamespace, 'Float64': SimpleNamespace,
        'Float64MultiArray': SimpleNamespace, 'TwistStamped': TwistStamped,
    }
    for service in ('ConfigureController', 'ListHardwareComponents', 'ListControllers',
                    'LoadController', 'SwitchController', 'UnloadController',
                    'SetBool', 'Trigger'):
        namespace[service] = SimpleNamespace(Request=SimpleNamespace)
    exec(compile(ast.fix_missing_locations(module), str(path), 'exec'), namespace)
    return namespace[name]


NodeClass = extract_class('action_chunk_executor_node.py', 'ActionChunkExecutorNode', {
    '_command_lock', '_state_lock', '_command_epoch', '_motion_requested',
    '_activation_suppressed', '_stopping_generation', '_zero_until_monotonic',
    '_last_chunk_received_monotonic', '_last_debug_generation',
    '_last_debug_action_index', '_last_exhaustion_warning_generation',
    '_last_activation_warning',
})


@pytest.fixture(params=MODES)
def node(request):
    """Use real state initialization and core; collect all command channels."""
    instance = NodeClass()
    instance.now = 10.0
    instance._now = lambda: instance.now
    instance._action_mode = request.param
    instance._action_executor = ActionExecutor(
        action_mode=request.param, clock=instance._now,
    )
    instance._debug = False
    instance._input_timeout_s = 0.0
    instance._publish_zero_on_completion = False
    instance._release_controllers_on_completion = False
    instance._zero_hold_s = 0.02
    instance._publish_gripper_commands = True
    instance._gripper_command_mode = 'effort'
    instance._gripper_command_message_type = 'float64'
    instance._gripper_effort_n = 10.0
    instance._base_frame = 'base'
    instance._marker_deltas_for_actions = lambda actions: None
    instance._clear_markers = Mock()
    instance._controller_switcher = Mock()
    instance._controller_switcher.is_active.return_value = True
    instance.get_logger = Mock(return_value=Mock())
    instance.get_clock = lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(to_msg=lambda: instance.now))
    instance.outputs = []
    for attribute, channel in (('_twist_pub', 'twist'),
                               ('_joint_velocity_pub', 'arm'),
                               ('_gripper_pub', 'gripper')):
        setattr(instance, attribute, SimpleNamespace(
            publish=lambda msg, channel=channel: instance.outputs.append((channel, msg))))
    instance._ready_pub = Mock()
    return instance


def chunk(node, timestamp=None, value=0.1):
    """Build a fresh valid chunk in the selected action representation."""
    if node._action_mode == 'cartesian_delta_pose':
        action = [value, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.5]
    elif node._action_mode == 'joint_velocity':
        action = [value] * 7 + [0.5]
    else:
        action = [value, 0.0, 0.0, 0.0, 0.0, 0.0, 0.5]
    return SimpleNamespace(data=[node.now if timestamp is None else timestamp] + action * 15)


def prepare(node):
    """Call the unchanged service entry point and verify success."""
    assert node._prepare_callback(None, SimpleNamespace()).success


def stop(node):
    """Record the command count at the successful stop response boundary."""
    assert node._stop_callback(None, SimpleNamespace()).success
    return len(node.outputs)


def command_values(output):
    """Flatten either arm or twist messages without assuming a mode."""
    channel, message = output
    if channel == 'twist':
        return [getattr(vector, axis) for vector in
                (message.twist.linear, message.twist.angular) for axis in ('x', 'y', 'z')]
    return message.data


def start_thread(callback):
    """Capture worker failures and bound joins rather than hanging pytest."""
    result = Future()

    def run():
        try:
            result.set_result(callback())
        except BaseException as error:
            result.set_exception(error)

    thread = threading.Thread(target=run, daemon=True)
    thread.start()
    return result, thread


def finish_thread(worker):
    """Surface worker exceptions and prove the callback did not deadlock."""
    result, thread = worker
    thread.join(timeout=3.0)
    assert not thread.is_alive(), 'callback deadlocked'
    return result.result(timeout=0)


def test_prepared_empty_executor_is_silent_until_real_chunk_arrives(node):
    """Preparation may arm providers, but must not create a zero-command stream."""
    prepare(node)
    for _ in range(5):
        node._control_callback()
    assert node.outputs == []
    assert not node._motion_requested
    node._controller_switcher.prepare.assert_called_once()
    before_stop = len(node.outputs)
    stopped_count = stop(node)
    assert stopped_count - before_stop <= 1
    assert node._activation_suppressed
    assert not node._motion_requested
    for _ in range(20):
        node._control_callback()
    node._trajectory_callback(chunk(node))
    node._control_callback()
    assert len(node.outputs) == stopped_count
    assert node._action_executor.snapshot().trajectory is None
    node._controller_switcher.request_active.assert_called_once_with(
        False, release_controllers=False)

    prepare(node)
    node._control_callback()
    assert len(node.outputs) == stopped_count
    node._trajectory_callback(chunk(node))
    node._control_callback()
    assert any(command_values(node.outputs[-2]))
    assert node.outputs[-1][0] == 'gripper'


@pytest.mark.parametrize('block_channel', ['motion', 'gripper'])
def test_stop_waits_for_inflight_publish_and_then_remains_silent(node, block_channel):
    """Stop cannot respond between an in-flight arm/twist and gripper write."""
    prepare(node)
    node._trajectory_callback(chunk(node))
    entered = threading.Event()
    release = threading.Event()
    stopping = threading.Event()
    publisher = (node._gripper_pub if block_channel == 'gripper' else
                 node._joint_velocity_pub if node._action_mode == 'joint_velocity' else
                 node._twist_pub)
    publish = publisher.publish

    def blocked_publish(message):
        if not entered.is_set():
            entered.set()
            assert release.wait(3.0)
        publish(message)

    def stop_while_publishing():
        stopping.set()
        return stop(node)

    publisher.publish = blocked_publish
    control = start_thread(node._control_callback)
    stopper = None
    try:
        assert entered.wait(3.0)
        stopper = start_thread(stop_while_publishing)
        assert stopping.wait(3.0)
        # A bounded wait detects the old early service response; no sleeps.
        assert not stopper[0].done()
        with pytest.raises(TimeoutError):
            stopper[0].result(timeout=0.05)
    finally:
        release.set()
        finish_thread(control)
        if stopper is not None:
            stopped_count = finish_thread(stopper)
    assert len(node.outputs) == stopped_count
    assert len([output for output in node.outputs if output[0] == 'gripper']) == 1
    for _ in range(20):
        node._control_callback()
    node._trajectory_callback(chunk(node, value=0.2))
    node._control_callback()
    assert len(node.outputs) == stopped_count


@pytest.mark.parametrize('prepare_again', [False, True])
def test_stop_during_compilation_discards_chunk_without_blocking(node, monkeypatch, prepare_again):
    """A staged chunk cannot survive a stop, even across immediate prepare."""
    prepare(node)
    node._trajectory_callback(chunk(node))
    node.now += 0.01
    entered = threading.Event()
    release = threading.Event()
    compile_actions = ActionExecutor._compile_actions

    def blocked_compile(executor, actions):
        entered.set()
        assert release.wait(3.0)
        return compile_actions(executor, actions)

    monkeypatch.setattr(ActionExecutor, '_compile_actions', blocked_compile)
    receiver = start_thread(lambda: node._trajectory_callback(chunk(node, value=0.2)))
    try:
        assert entered.wait(3.0)
        # Control and stop must both finish while compilation remains blocked.
        finish_thread(start_thread(node._control_callback))
        stopped_count = finish_thread(start_thread(lambda: stop(node)))
        if prepare_again:
            finish_thread(start_thread(lambda: prepare(node)))
    finally:
        release.set()
        finish_thread(receiver)
    assert len(node.outputs) == stopped_count
    assert node._action_executor.snapshot().trajectory is None
    assert [call.args[0] for call in node._controller_switcher.request_active.call_args_list
            ] == [True, False]
    if not prepare_again:
        node._control_callback()
        assert len(node.outputs) == stopped_count


def test_replacement_chunk_has_no_zero_stutter_and_preserves_latest_blend(node, monkeypatch):
    """Compilation must not pause output or lose the latest blending command."""
    prepare(node)
    node._trajectory_callback(chunk(node))
    node._control_callback()
    node.outputs.clear()  # The first chunk may emit one initial zero, not replacements.
    previous_generation = node._action_executor.current_generation()
    node._action_executor.blend_time_s = 0.2
    node.now += 0.01
    entered = threading.Event()
    release = threading.Event()
    compile_actions = ActionExecutor._compile_actions

    def blocked_compile(executor, actions):
        entered.set()
        assert release.wait(3.0)
        return compile_actions(executor, actions)

    monkeypatch.setattr(ActionExecutor, '_compile_actions', blocked_compile)
    receiver = start_thread(lambda: node._trajectory_callback(chunk(node, value=0.2)))
    try:
        assert entered.wait(3.0)
        node.now += 0.01
        finish_thread(start_thread(node._control_callback))
        latest_command = node._action_executor._last_command
        before_install = len(node.outputs)
    finally:
        release.set()
        finish_thread(receiver)
    assert len(node.outputs) == before_install
    assert node._action_executor.current_generation() == previous_generation + 1
    assert node._action_executor._pre_switch_command is latest_command
    node._control_callback()
    assert all(any(command_values(output)) for output in node.outputs if output[0] != 'gripper')


def test_prepare_during_execution_preserves_trajectory_and_motion(node):
    prepare(node)
    node._trajectory_callback(chunk(node))
    node._control_callback()
    generation = node._action_executor.current_generation()
    node.outputs.clear()
    prepare(node)
    assert node._motion_requested
    assert node._action_executor.current_generation() == generation
    node._control_callback()
    assert any(command_values(node.outputs[-2]))


def test_prepare_during_zero_hold_does_not_cancel_completion(node):
    node._publish_zero_on_completion = True
    node._zero_hold_s = 0.5
    prepare(node)
    node._trajectory_callback(chunk(node))
    generation = node._action_executor.current_generation()
    node._begin_stop(generation, time.monotonic())
    deadline = node._zero_until_monotonic
    prepare(node)
    assert node._stopping_generation == generation
    assert node._zero_until_monotonic == deadline


def test_empty_trajectory_never_emits_idle_zero_even_if_motion_flag_remains(node):
    node._motion_requested = True
    for _ in range(20):
        node._control_callback()
    assert node.outputs == []


@pytest.mark.parametrize('publish_zero', [False, True])
@pytest.mark.parametrize('release_controllers', [False, True])
def test_completion_policy_unchanged(node, publish_zero, release_controllers):
    """Keep zero hold, generation clearing, and joint-mode handoff semantics."""
    node._publish_zero_on_completion = publish_zero
    node._release_controllers_on_completion = release_controllers
    node._zero_hold_s = 0.0
    prepare(node)
    node._trajectory_callback(chunk(node))
    node._controller_switcher.request_active.reset_mock()
    node.outputs.clear()
    node.now += 2.0
    finish_thread(start_thread(node._control_callback))
    assert node._action_executor.snapshot().trajectory is None
    assert not node._motion_requested
    assert not node._activation_suppressed
    assert bool(node.outputs) == publish_zero
    if node._action_mode == 'joint_velocity' and not release_controllers:
        node._controller_switcher.request_active.assert_not_called()
    else:
        node._controller_switcher.request_active.assert_called_once_with(
            False, release_controllers=release_controllers, release_diff_ik=True)
    node._trajectory_callback(chunk(node))
    assert node._motion_requested


def test_repeated_stop_and_shutdown_do_not_emit_more_commands(node):
    """Once explicitly stopped, shutdown and repeated stops stay silent too."""
    prepare(node)
    stopped_count = stop(node)
    stop(node)
    node.prepare_shutdown()
    node._control_callback()
    assert len(node.outputs) == stopped_count


@pytest.mark.parametrize('transition', ['prepare', 'chunk'])
def test_stop_serializes_with_prepare_and_final_chunk_activation(node, transition):
    """Activation cannot request motion after the stop service has replied."""
    entered = threading.Event()
    release = threading.Event()
    stopping = threading.Event()
    transitions = []

    def blocked_activation():
        # The short state lock must not be held across downstream calls.
        assert node._state_lock.acquire(blocking=False)
        node._state_lock.release()
        entered.set()
        assert release.wait(3.0)
        transitions.append(True)

    def request_active(active, **kwargs):
        if active:
            blocked_activation()
        else:
            transitions.append(False)

    def stop_while_activating():
        stopping.set()
        return stop(node)

    node._controller_switcher.prepare.side_effect = blocked_activation
    node._controller_switcher.request_active.side_effect = request_active
    activator = start_thread(lambda: prepare(node) if transition == 'prepare'
                             else node._trajectory_callback(chunk(node)))
    stopper = None
    try:
        assert entered.wait(3.0)
        if transition == 'chunk':
            assert node._action_executor.snapshot().trajectory is not None
        stopper = start_thread(stop_while_activating)
        assert stopping.wait(3.0)
        with pytest.raises(TimeoutError):
            stopper[0].result(timeout=0.05)
    finally:
        release.set()
        finish_thread(activator)
        if stopper is not None:
            stopped_count = finish_thread(stopper)
    assert transitions == [True, False]
    assert node._action_executor.snapshot().trajectory is None
    node._control_callback()
    assert len(node.outputs) == stopped_count


def test_stop_latches_suppression_before_terminal_zero_and_clear(node):
    """Neither publication nor executor clearing happens before suppression."""
    prepare(node)
    node._trajectory_callback(chunk(node))
    observed = []

    def check_suppressed():
        assert node._activation_suppressed
        assert not node._motion_requested
        assert node._state_lock.acquire(blocking=False)
        node._state_lock.release()

    publish_zero = node._publish_zero_command
    clear = node._action_executor.clear

    def terminal_zero():
        check_suppressed()
        observed.append('zero')
        publish_zero()

    def clear_executor():
        check_suppressed()
        observed.append('clear')
        return clear()

    node._publish_zero_command = terminal_zero
    node._action_executor.clear = clear_executor
    finish_thread(start_thread(lambda: stop(node)))
    assert observed == ['zero', 'clear']


def test_replacement_cancels_completion_zero_hold_without_stutter(node):
    """A replacement still cancels an old generation's natural zero hold."""
    node._publish_zero_on_completion = True
    node._zero_hold_s = 30.0
    prepare(node)
    node._trajectory_callback(chunk(node))
    old_generation = node._action_executor.current_generation()
    node.now += 2.0
    node._control_callback()
    assert node._stopping_generation == old_generation
    count = len(node.outputs)
    node._trajectory_callback(chunk(node))
    assert node._stopping_generation is None
    assert len(node.outputs) == count
    node._control_callback()
    assert node._motion_requested
    assert node._action_executor.current_generation() == old_generation + 1
    assert any(command_values(node.outputs[-2]))
    assert node.outputs[-1][0] == 'gripper'


def test_stopped_poll_leaves_externally_enabled_providers_alone(node):
    """Real coordinator polling must not reclaim providers after handoff."""
    coordinator_class = extract_class('controller_switcher.py', 'ControllerSwitchCoordinator')
    ros_node = Mock()

    def create_client(*args, **kwargs):
        client = Mock()
        client.service_is_ready.return_value = True
        client.pending = []

        def call_async(request):
            future = Future()
            client.pending.append(future)
            return future

        client.call_async.side_effect = call_async
        return client

    ros_node.create_client.side_effect = create_client
    coordinator = coordinator_class(
        node=ros_node, controller_manager_name='/manager',
        motion_controllers=['arm', 'gripper'], conflicting_controllers=[],
        diff_ik_enable_service='/ik', velocity_shaping_enable_service='/shaping',
        recovery_service='', recovery_settle_s=0.0,
        callback_group=object(), diff_ik_feedback_required=True,
        velocity_shaping_feedback_required=True,
    )
    coordinator._states = {'arm': 'active', 'gripper': 'active'}
    coordinator._last_state_update = time.monotonic()
    coordinator._startup_probe_pending = False
    coordinator._desired_active = True
    coordinator._lifecycle_engaged = True
    coordinator.update_diff_ik_state(True)
    coordinator.update_velocity_shaping_state(True)
    node._controller_switcher = coordinator
    stopped_count = stop(node)
    coordinator.update_diff_ik_state(False)
    # Complete the actual outstanding requests, in provider shutdown order.
    coordinator._diff_ik_client.pending[0].set_result(
        SimpleNamespace(success=True, message='stopped'))
    coordinator.update_velocity_shaping_state(False)
    coordinator._velocity_shaping_client.pending[0].set_result(
        SimpleNamespace(success=True, message='stopped'))
    coordinator.poll()
    assert not coordinator._lifecycle_engaged
    calls = (coordinator._diff_ik_client.call_async.call_count,
             coordinator._velocity_shaping_client.call_async.call_count)
    coordinator.update_diff_ik_state(True)
    coordinator.update_velocity_shaping_state(True)
    for _ in range(10):
        node._controller_poll_callback()
        node._control_callback()
    assert calls == (coordinator._diff_ik_client.call_async.call_count,
                     coordinator._velocity_shaping_client.call_async.call_count)
    coordinator._switch_client.call_async.assert_not_called()
    assert len(node.outputs) == stopped_count
