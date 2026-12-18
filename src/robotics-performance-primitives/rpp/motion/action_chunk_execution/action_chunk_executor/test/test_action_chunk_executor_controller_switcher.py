# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Acceptance tests of the executor's ros2_control switch coordinator, with ROS import stubs."""

from concurrent.futures import Future
from pathlib import Path
import sys
import threading
import time
import types
from unittest.mock import Mock, patch

import pytest

_PKG_ROOT = Path(__file__).resolve().parents[1]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))


def _ros_import_stubs() -> dict:
    """Return import-only ROS stubs for tests that bypass ROS construction."""
    controller_services = types.ModuleType("controller_manager_msgs.srv")
    for name in (
        "ConfigureController",
        "ListHardwareComponents",
        "ListControllers",
        "LoadController",
        "SwitchController",
        "UnloadController",
    ):
        request = type('Request', (types.SimpleNamespace,), {'STRICT': 2})
        setattr(controller_services, name, type(name, (), {'Request': request}))
    controller_package = types.ModuleType("controller_manager_msgs")
    controller_package.srv = controller_services

    std_services = types.ModuleType("std_srvs.srv")
    std_services.SetBool = type("SetBool", (), {'Request': types.SimpleNamespace})
    std_services.Trigger = type("Trigger", (), {'Request': types.SimpleNamespace})
    std_package = types.ModuleType("std_srvs")
    std_package.srv = std_services

    callback_groups = types.ModuleType("rclpy.callback_groups")
    callback_groups.CallbackGroup = type("CallbackGroup", (), {})
    duration = types.ModuleType("rclpy.duration")
    duration.Duration = type(
        "Duration", (types.SimpleNamespace,), {'to_msg': lambda self: self}
    )
    node = types.ModuleType("rclpy.node")
    node.Node = type("Node", (), {})
    rclpy_package = types.ModuleType("rclpy")
    rclpy_package.callback_groups = callback_groups
    rclpy_package.duration = duration
    rclpy_package.node = node

    return {
        "controller_manager_msgs": controller_package,
        "controller_manager_msgs.srv": controller_services,
        "std_srvs": std_package,
        "std_srvs.srv": std_services,
        "rclpy": rclpy_package,
        "rclpy.callback_groups": callback_groups,
        "rclpy.duration": duration,
        "rclpy.node": node,
    }


# The stubs replace ROS only while the coordinator module is imported; the module keeps
# references to them, and the other tests of the session see the real modules. The module
# stays registered so that monkeypatch can resolve it by name.
SWITCHER_MODULE = 'action_chunk_executor.controller_switcher'
import action_chunk_executor  # noqa: E402,F401  (imported outside the stubbed scope)
with patch.dict(sys.modules, _ros_import_stubs()):
    from action_chunk_executor.controller_switcher import ControllerSwitchCoordinator
    switcher_module = sys.modules[SWITCHER_MODULE]
sys.modules[SWITCHER_MODULE] = switcher_module


def coordinator_for_ownership_test(
    *, diff_ik_enabled: bool, feedback_received: bool
) -> ControllerSwitchCoordinator:
    """Create only the coordinator state needed for ownership transitions."""
    coordinator = ControllerSwitchCoordinator.__new__(ControllerSwitchCoordinator)
    coordinator._controllers = ()
    coordinator._diff_ik_client = object()
    coordinator._velocity_shaping_client = None
    coordinator._lock = threading.Lock()
    coordinator._desired_active = True
    coordinator._desired_diff_ik = True
    coordinator._diff_ik_enabled = diff_ik_enabled
    coordinator._diff_ik_owned = True
    coordinator._release_diff_ik_after_disable = False
    coordinator._diff_ik_requested = None
    coordinator._diff_ik_request_deadline = 0.0
    coordinator._diff_ik_feedback_received = feedback_received
    coordinator.poll = lambda: None
    return coordinator


def test_completion_releases_diff_ik_after_disable_feedback():
    coordinator = coordinator_for_ownership_test(
        diff_ik_enabled=True,
        feedback_received=True,
    )

    coordinator.request_active(False, release_diff_ik=True)

    assert coordinator._diff_ik_owned
    assert coordinator._release_diff_ik_after_disable

    coordinator.update_diff_ik_state(False)

    assert not coordinator._diff_ik_owned
    assert not coordinator._release_diff_ik_after_disable

    coordinator.update_diff_ik_state(True)
    assert coordinator._diff_ik_enabled
    assert not coordinator._diff_ik_owned


def test_completion_releases_already_disabled_diff_ik_immediately():
    coordinator = coordinator_for_ownership_test(
        diff_ik_enabled=False,
        feedback_received=True,
    )

    coordinator.request_active(False, release_diff_ik=True)

    assert not coordinator._diff_ik_owned
    assert not coordinator._release_diff_ik_after_disable


def test_new_trajectory_reacquires_diff_ik_ownership():
    coordinator = coordinator_for_ownership_test(
        diff_ik_enabled=False,
        feedback_received=True,
    )
    coordinator._diff_ik_owned = False

    coordinator.request_active(True)

    assert coordinator._diff_ik_owned
    assert not coordinator._release_diff_ik_after_disable


def test_new_trajectory_clears_a_latched_activation_block():
    coordinator = coordinator_for_ownership_test(
        diff_ik_enabled=False,
        feedback_received=True,
    )
    coordinator._activation_blocked = True
    coordinator._runtime_recovery_required = True
    coordinator._recovery_attempted = True
    coordinator._states = {'arm_forward_velocity_controller': 'active'}
    coordinator._last_state_update = 123.0
    coordinator._lifecycle_engaged = True

    coordinator.request_active(True)

    assert not coordinator._activation_blocked
    assert not coordinator._runtime_recovery_required
    assert not coordinator._recovery_attempted
    assert coordinator._states is None
    assert coordinator._last_state_update == 0.0


def test_new_trajectory_forces_diff_ik_reactivation_after_completion():
    coordinator = coordinator_for_ownership_test(
        diff_ik_enabled=False,
        feedback_received=True,
    )
    coordinator._desired_diff_ik = False
    coordinator._diff_ik_requested = False
    coordinator._diff_ik_request_deadline = 123.0

    coordinator.request_active(True)

    assert coordinator._desired_diff_ik
    assert coordinator._diff_ik_requested is None
    assert coordinator._diff_ik_request_deadline == 0.0


def test_prepare_does_not_claim_diff_ik_ownership():
    coordinator = coordinator_for_ownership_test(
        diff_ik_enabled=True,
        feedback_received=True,
    )
    coordinator._desired_diff_ik = False

    coordinator.prepare()

    assert not coordinator._diff_ik_owned
    assert not coordinator._release_diff_ik_after_disable


def test_healthy_hardware_probe_retries_controller_convergence():
    coordinator = ControllerSwitchCoordinator.__new__(ControllerSwitchCoordinator)
    coordinator._lock = threading.Lock()
    coordinator._recovery_check_pending = True
    coordinator._operation_kind = "hardware_probe"
    coordinator._recovery_failure_message = "switch failed"
    coordinator._desired_active = True
    coordinator._recovery_client = object()
    coordinator._recovery_attempted = True
    coordinator._activation_blocked = True
    coordinator._runtime_recovery_required = True
    coordinator._next_retry = 1.0
    coordinator._warn = lambda message: None
    coordinator._node = types.SimpleNamespace(
        get_logger=lambda: types.SimpleNamespace(
            warning=lambda message: None,
        )
    )
    coordinator.poll_called = False
    coordinator.poll = lambda: setattr(coordinator, "poll_called", True)

    component = types.SimpleNamespace(
        state=types.SimpleNamespace(label="active")
    )
    future = types.SimpleNamespace(
        result=lambda: types.SimpleNamespace(component=[component])
    )

    coordinator._hardware_state_done(future)

    assert not coordinator._activation_blocked
    assert not coordinator._runtime_recovery_required
    assert coordinator._next_retry == 0.0
    assert coordinator.poll_called


def test_recovery_timeout_unblocks_state_machine_and_ignores_late_result():
    coordinator = ControllerSwitchCoordinator.__new__(ControllerSwitchCoordinator)
    coordinator._lock = threading.Lock()
    coordinator._controllers = ("arm_forward_velocity_controller",)
    coordinator._diff_ik_client = None
    coordinator._velocity_shaping_client = None
    coordinator._operation_kind = "recover_hardware"
    coordinator._operation_started = 0.0
    coordinator._recovery_timeout_s = 0.0
    coordinator._retry_backoff_s = 0.5
    coordinator._activation_blocked = False
    coordinator._runtime_recovery_required = True
    coordinator._next_retry = 0.0
    coordinator._desired_active = True
    coordinator._desired_diff_ik = False
    coordinator._states = None
    coordinator._last_state_update = 0.0
    coordinator._lifecycle_engaged = True
    coordinator._startup_probe_pending = False
    coordinator._warn = lambda message: None

    coordinator.poll()

    assert coordinator._operation_kind is None
    assert coordinator._activation_blocked
    assert not coordinator._runtime_recovery_required

    coordinator._recovery_done(
        types.SimpleNamespace(
            result=lambda: types.SimpleNamespace(success=True, message="late")
        )
    )

    assert coordinator._operation_kind is None


def test_missing_enable_service_invalidates_cached_state_for_restart():
    coordinator = ControllerSwitchCoordinator.__new__(ControllerSwitchCoordinator)
    coordinator._lock = threading.Lock()
    coordinator._diff_ik_enabled = True
    coordinator._diff_ik_requested = True
    coordinator._diff_ik_request_deadline = 123.0
    coordinator._velocity_shaping_enabled = True
    coordinator._velocity_shaping_requested = True
    coordinator._velocity_shaping_request_deadline = 123.0
    coordinator._diff_ik_feedback_required = False
    coordinator._velocity_shaping_feedback_required = False

    coordinator._invalidate_enable_service_state("differential-IK")
    coordinator._invalidate_enable_service_state("velocity shaping")

    assert not coordinator._diff_ik_enabled
    assert coordinator._diff_ik_requested is None
    assert not coordinator._velocity_shaping_enabled
    assert coordinator._velocity_shaping_requested is None


def test_failed_enable_invalidates_feedback_but_preserves_recovery_and_block():
    coordinator = ControllerSwitchCoordinator.__new__(ControllerSwitchCoordinator)
    coordinator._lock = threading.Lock()
    coordinator._diff_ik_enabled = True
    coordinator._velocity_shaping_enabled = True
    coordinator._diff_ik_requested = True
    coordinator._velocity_shaping_requested = True
    coordinator._diff_ik_request_deadline = 123.0
    coordinator._velocity_shaping_request_deadline = 123.0
    coordinator._diff_ik_feedback_required = False
    coordinator._velocity_shaping_feedback_required = False
    coordinator._activation_blocked = True
    coordinator._runtime_recovery_required = True
    coordinator._recovery_attempted = True
    coordinator._retry_backoff_s = 0.5
    coordinator._next_retry = 0.0
    coordinator._warn = lambda message: None
    coordinator.poll = lambda: None

    coordinator._enable_service_done(
        types.SimpleNamespace(
            result=lambda: types.SimpleNamespace(
                success=False, message="service unavailable"
            )
        ),
        "velocity shaping",
        True,
    )

    assert not coordinator._velocity_shaping_enabled
    assert coordinator._velocity_shaping_requested is None
    assert coordinator._activation_blocked
    assert coordinator._runtime_recovery_required
    assert coordinator._recovery_attempted


def test_velocity_shaping_feedback_loss_requests_reactivation():
    coordinator = lifecycle_coordinator()
    coordinator._velocity_shaping_feedback_received = True
    coordinator._velocity_shaping_enabled = True
    coordinator._velocity_shaping_requested = None
    coordinator._velocity_shaping_request_deadline = time.monotonic() - 1.0
    coordinator._desired_active = True
    coordinator._desired_diff_ik = False
    coordinator._node = types.SimpleNamespace(
        get_logger=lambda: types.SimpleNamespace(
            warning=lambda message: None,
        )
    )
    coordinator.poll_called = False
    coordinator.poll = lambda: setattr(coordinator, "poll_called", True)

    coordinator.update_velocity_shaping_state(False)

    assert not coordinator._velocity_shaping_enabled
    assert coordinator.poll_called


def lifecycle_coordinator() -> ControllerSwitchCoordinator:
    """Construct real coordinator state with manually completed ROS clients."""
    def create_client(service_type, name, **kwargs):
        del service_type, kwargs
        client = Mock(srv_name=name)
        client.service_is_ready.return_value = True
        client.call_async.side_effect = lambda request: Future()
        return client

    node = Mock()
    node.create_client.side_effect = create_client
    return ControllerSwitchCoordinator(
        node=node,
        controller_manager_name='/manager',
        motion_controllers=['arm', 'gripper'],
        conflicting_controllers=['trajectory'],
        diff_ik_enable_service='/ik/enable',
        velocity_shaping_enable_service='/shaper/enable',
        recovery_service='/recover',
        recovery_settle_s=0.0,
        callback_group=object(),
        diff_ik_feedback_required=True,
        velocity_shaping_feedback_required=True,
    )


def report_controllers(coordinator, **states) -> None:
    """Deliver a controller list as a completed service result."""
    future = Future()
    future.set_result(types.SimpleNamespace(controller=[
        types.SimpleNamespace(name=name, state=state)
        for name, state in states.items()
    ]))
    coordinator._controller_states_done(future)


def report_hardware(coordinator, state='active') -> None:
    """Complete the pending hardware-state probe."""
    future = Future()
    future.set_result(types.SimpleNamespace(component=[
        types.SimpleNamespace(state=types.SimpleNamespace(label=state))
    ]))
    coordinator._hardware_state_done(future)


def test_provider_stop_converges_without_reenable_or_controller_release():
    coordinator = lifecycle_coordinator()
    coordinator._states = {'arm': 'active', 'gripper': 'active'}
    coordinator._last_state_update = time.monotonic()
    coordinator._startup_probe_pending = False
    coordinator._lifecycle_engaged = True
    coordinator._desired_active = True
    coordinator._diff_ik_feedback_received = True
    coordinator._velocity_shaping_feedback_received = True
    coordinator._velocity_shaping_enabled = True
    future = Future()
    coordinator._velocity_shaping_client.call_async.side_effect = lambda request: future

    coordinator.request_active(False, release_controllers=False)
    assert not coordinator._velocity_shaping_client.call_async.call_args.args[0].data
    coordinator.update_velocity_shaping_state(False)
    future.set_result(types.SimpleNamespace(success=True, message='stopped'))
    for _ in range(5):
        coordinator.poll()
    assert coordinator._velocity_shaping_client.call_async.call_count == 1
    coordinator._switch_client.call_async.assert_not_called()
    assert not coordinator._lifecycle_engaged
    assert not coordinator.is_active()


def test_explicit_stop_reconverges_after_external_homing_enabled_provider():
    coordinator = lifecycle_coordinator()
    coordinator._states = {'arm': 'active', 'gripper': 'active'}
    coordinator._last_state_update = time.monotonic()
    coordinator._startup_probe_pending = False
    coordinator._lifecycle_engaged = False
    coordinator._velocity_shaping_feedback_received = True
    coordinator._velocity_shaping_enabled = True
    coordinator.request_active(False)
    assert coordinator._lifecycle_engaged
    assert coordinator._velocity_shaping_client.call_async.call_args.args[0].data is False
    coordinator._switch_client.call_async.assert_not_called()


def test_prepare_enables_shaping_without_disabling_it_on_next_poll():
    coordinator = lifecycle_coordinator()
    coordinator._diff_ik_feedback_received = True
    coordinator._velocity_shaping_feedback_received = True
    future = Future()
    coordinator._velocity_shaping_client.call_async.side_effect = lambda request: future
    coordinator.prepare()
    report_controllers(coordinator, arm='active', gripper='active')
    assert coordinator._velocity_shaping_client.call_async.call_args.args[0].data
    coordinator.update_velocity_shaping_state(True)
    future.set_result(types.SimpleNamespace(success=True, message='armed'))
    for _ in range(5):
        coordinator.poll()
    assert coordinator.is_active()
    assert coordinator._velocity_shaping_client.call_async.call_count == 1
    coordinator._switch_client.call_async.assert_not_called()


def test_disarmed_startup_probe_only_reads_controller_state():
    coordinator = lifecycle_coordinator()
    coordinator.startup_probe(prepare=False)
    report_controllers(coordinator, broadcaster='active', arm='inactive', gripper='inactive')
    coordinator.poll()
    assert not coordinator._desired_active
    for client in (
        coordinator._switch_client, coordinator._configure_client, coordinator._load_client,
        coordinator._diff_ik_client, coordinator._velocity_shaping_client,
        coordinator._recovery_client,
    ):
        client.call_async.assert_not_called()


def test_staggered_startup_with_external_ik_does_not_consume_recovery():
    coordinator = lifecycle_coordinator()
    coordinator.update_diff_ik_state(True)
    coordinator.startup_probe()

    report_controllers(coordinator, broadcaster='active')
    assert not coordinator._runtime_recovery_required
    assert not coordinator._recovery_attempted
    coordinator._hardware_list_client.call_async.assert_not_called()
    report_controllers(coordinator, broadcaster='active', gripper='active')
    assert not coordinator._activation_blocked

    coordinator._next_retry = 0.0
    report_controllers(coordinator, broadcaster='active', gripper='active', arm='active')
    coordinator._velocity_shaping_client.call_async.assert_called_once()
    assert coordinator._velocity_shaping_client.call_async.call_args.args[0].data
    assert not coordinator.is_active()  # Service dispatch is not armed feedback.
    coordinator.update_velocity_shaping_state(True)
    assert coordinator.is_active()


def test_runtime_loss_dispatches_recovery_for_unhealthy_hardware():
    coordinator = lifecycle_coordinator()
    coordinator.poll = Mock()
    coordinator._desired_active = True
    coordinator.update_diff_ik_state(True)
    coordinator.update_velocity_shaping_state(True)
    report_controllers(coordinator, arm='active', gripper='active')
    report_controllers(coordinator, arm='inactive', gripper='active')
    assert coordinator._runtime_recovery_required
    assert not coordinator._recovery_attempted

    coordinator._check_hardware_before_recovery()
    report_hardware(coordinator, 'inactive')
    coordinator._recovery_client.call_async.assert_called_once()
    assert coordinator._recovery_attempted


def test_healthy_skip_allows_incomplete_lists_until_reconvergence():
    coordinator = lifecycle_coordinator()
    coordinator.poll = Mock()
    coordinator._desired_active = True
    coordinator.update_diff_ik_state(True)
    report_controllers(coordinator, arm='active', gripper='active')
    report_controllers(coordinator, gripper='active')
    coordinator._check_hardware_before_recovery()
    report_hardware(coordinator)
    for _ in range(3):
        report_controllers(coordinator, gripper='active')
        assert not coordinator._activation_blocked
        assert not coordinator._runtime_recovery_required
        assert not coordinator._recovery_attempted
    report_controllers(coordinator, arm='active', gripper='active')
    coordinator._recovery_client.call_async.assert_not_called()


def test_runtime_loss_is_detected_even_after_both_auxiliary_states_go_false():
    coordinator = lifecycle_coordinator()
    coordinator.poll = Mock()
    coordinator._desired_active = True
    report_controllers(coordinator, arm='active', gripper='active')
    coordinator.update_diff_ik_state(False)
    coordinator.update_velocity_shaping_state(False)
    report_controllers(coordinator, arm='inactive', gripper='active')
    assert coordinator._runtime_recovery_required
    assert not coordinator._activation_blocked


def test_recovered_controllers_must_reconverge_before_a_second_runtime_loss():
    coordinator = lifecycle_coordinator()
    coordinator.poll = Mock()
    coordinator._desired_active = True
    report_controllers(coordinator, arm='active', gripper='active')
    report_controllers(coordinator, gripper='active')
    coordinator._check_hardware_before_recovery()
    report_hardware(coordinator, 'inactive')
    coordinator._request_reload_list = Mock()
    future = Future()
    future.set_result(types.SimpleNamespace(success=True, message='recovered'))
    coordinator._recovery_done(future)
    assert coordinator._recovery_completed
    assert not coordinator._runtime_recovery_required
    coordinator._request_reload_list.assert_called_once()

    for states in ({}, {'arm': 'inactive'}, {'arm': 'active', 'gripper': 'inactive'}):
        report_controllers(coordinator, **states)
        assert not coordinator._activation_blocked
        assert not coordinator._runtime_recovery_required
        assert not coordinator._controllers_verified_active
    report_controllers(coordinator, arm='active', gripper='active')
    assert coordinator._controllers_verified_active
    report_controllers(coordinator, arm='inactive', gripper='active')
    assert coordinator._activation_blocked
    assert 'after recovery' in coordinator.status()
    coordinator._recovery_client.call_async.assert_called_once()


def test_prepare_starts_fresh_baseline_without_claiming_ready():
    coordinator = lifecycle_coordinator()
    coordinator.poll = Mock()
    coordinator._desired_active = True
    coordinator._controllers_verified_active = True
    coordinator._recovery_attempted = True
    coordinator._recovery_completed = True
    coordinator._activation_blocked = True
    coordinator._activation_block_reason = 'previous fault'
    coordinator.prepare()
    assert not coordinator._controllers_verified_active
    assert not coordinator._recovery_attempted
    assert not coordinator._recovery_completed
    assert not coordinator._activation_blocked
    assert coordinator._activation_block_reason == ''
    assert not coordinator.is_active()
    report_controllers(coordinator, gripper='active')
    assert not coordinator._runtime_recovery_required
    assert not coordinator._activation_blocked


def test_intentional_release_is_not_runtime_loss():
    coordinator = lifecycle_coordinator()
    coordinator.poll = Mock()
    coordinator._desired_active = True
    report_controllers(coordinator, arm='active', gripper='active')
    coordinator.request_active(False, release_controllers=True)
    report_controllers(coordinator, arm='inactive', gripper='inactive')
    assert not coordinator._controllers_verified_active
    assert not coordinator._runtime_recovery_required
    assert not coordinator._recovery_attempted


@pytest.mark.parametrize('field', ['_activation_blocked', '_runtime_recovery_required'])
def test_ready_is_false_during_block_or_hardware_recovery(field):
    coordinator = lifecycle_coordinator()
    coordinator.poll = Mock()
    coordinator._desired_active = True
    coordinator.update_diff_ik_state(True)
    coordinator.update_velocity_shaping_state(True)
    report_controllers(coordinator, arm='active', gripper='active')
    assert coordinator.is_active()
    setattr(coordinator, field, True)
    assert not coordinator.is_active()


def test_recovery_service_absence_does_not_consume_attempt():
    coordinator = lifecycle_coordinator()
    coordinator._recovery_client.service_is_ready.return_value = False
    coordinator._request_recovery()
    assert not coordinator._recovery_attempted
    coordinator._recovery_client.call_async.assert_not_called()


def test_recovery_dispatch_exception_does_not_consume_attempt():
    coordinator = lifecycle_coordinator()
    coordinator._recovery_client.call_async.side_effect = RuntimeError('cannot dispatch')
    coordinator._request_recovery()
    assert not coordinator._recovery_attempted
    assert coordinator._operation_kind is None
    assert 'request sent' not in str(coordinator._node.get_logger().warning.call_args_list)


def test_recovery_timeout_uses_dispatch_time_and_remains_fail_closed(monkeypatch):
    coordinator = lifecycle_coordinator()
    coordinator._desired_active = True
    coordinator._operation_started = 1.0  # Older probe must not age this call.
    monkeypatch.setattr('action_chunk_executor.controller_switcher.time.monotonic', lambda: 100.0)
    coordinator._request_recovery()
    assert coordinator._operation_started == 100.0
    coordinator.poll()
    assert coordinator._operation_kind == 'recover_hardware'
    monkeypatch.setattr('action_chunk_executor.controller_switcher.time.monotonic', lambda: 131.0)
    coordinator.poll()
    assert coordinator._activation_blocked
    assert 'timed out' in coordinator.status()


@pytest.mark.parametrize('recovery_available', [True, False])
def test_unhealthy_hardware_without_recovery_budget_blocks(recovery_available):
    coordinator = lifecycle_coordinator()
    coordinator._desired_active = True
    if recovery_available:
        coordinator._recovery_attempted = True
    else:
        coordinator._recovery_client = None
    coordinator._check_hardware_before_recovery()
    report_hardware(coordinator, 'inactive')
    assert coordinator._activation_blocked
    assert not coordinator.is_active()


def test_hardware_probe_exception_is_not_treated_as_healthy():
    coordinator = lifecycle_coordinator()
    coordinator._desired_active = True
    coordinator._check_hardware_before_recovery()
    future = Future()
    future.set_exception(RuntimeError('provider restarted'))
    coordinator._hardware_state_done(future)
    assert coordinator._activation_blocked
    assert 'probe failed' in coordinator.status()
    coordinator._switch_client.call_async.assert_not_called()
    coordinator._recovery_client.call_async.assert_not_called()


@pytest.mark.parametrize('component', ['velocity_shaping', 'diff_ik'])
def test_inactive_feedback_reports_block_and_throttles_without_dispatch(monkeypatch, component):
    coordinator = lifecycle_coordinator()
    coordinator._desired_active = True
    coordinator._desired_diff_ik = True
    coordinator._activation_blocked = True
    coordinator._activation_block_reason = 'test fault; prepare required'
    monkeypatch.setattr('action_chunk_executor.controller_switcher.time.monotonic', lambda: 100.0)
    update = getattr(coordinator, f'update_{component}_state')
    update(True)
    for _ in range(30):
        update(False)
    logger = coordinator._node.get_logger()
    logger.warning.assert_called_once()
    message = logger.warning.call_args.args[0]
    assert 'became inactive' in message
    assert 'activation_blocked=True' in message
    assert 'prepare required' in message
    assert 'requesting reactivation' not in message
    coordinator._velocity_shaping_client.call_async.assert_not_called()
    coordinator._diff_ik_client.call_async.assert_not_called()
    monkeypatch.setattr('action_chunk_executor.controller_switcher.time.monotonic', lambda: 102.0)
    update(False)
    assert logger.warning.call_count == 2
    assert 'remains inactive' in logger.warning.call_args.args[0]


def test_feedback_warnings_are_throttled_independently(monkeypatch):
    coordinator = lifecycle_coordinator()
    coordinator.poll = Mock()
    coordinator._desired_active = True
    coordinator._desired_diff_ik = True
    monkeypatch.setattr('action_chunk_executor.controller_switcher.time.monotonic', lambda: 100.0)
    for _ in range(20):
        coordinator.update_diff_ik_state(False)
        coordinator.update_velocity_shaping_state(False)
    assert coordinator._node.get_logger().warning.call_count == 2


def test_accepted_enable_still_waits_for_authoritative_feedback():
    coordinator = lifecycle_coordinator()
    coordinator.poll = Mock()
    coordinator._desired_active = True
    coordinator.update_diff_ik_state(True)
    report_controllers(coordinator, arm='active', gripper='active')
    future = Future()
    future.set_result(types.SimpleNamespace(success=True, message='armed'))
    coordinator._enable_service_done(future, 'velocity shaping', True)
    assert not coordinator.is_active()
    coordinator.update_velocity_shaping_state(True)
    assert coordinator.is_active()
    coordinator.is_active()
    messages = [call.args[0] for call in coordinator._node.get_logger().info.call_args_list]
    assert messages.count('Motion path ready: controllers and required feedback verified') == 1


def test_stopping_rejection_retries_without_resetting_recovery_budget(monkeypatch):
    coordinator = lifecycle_coordinator()
    coordinator._desired_active = True
    coordinator._recovery_attempted = True
    coordinator.update_diff_ik_state(True)
    monkeypatch.setattr('action_chunk_executor.controller_switcher.time.monotonic', lambda: 100.0)
    report_controllers(coordinator, arm='active', gripper='active')
    future = Future()
    future.set_result(types.SimpleNamespace(success=False, message='still stopping'))
    coordinator._enable_service_done(future, 'velocity shaping', True)
    assert coordinator._recovery_attempted
    assert not coordinator._activation_blocked
    coordinator.update_velocity_shaping_state(False)
    assert coordinator._velocity_shaping_client.call_async.call_count == 1
    monkeypatch.setattr('action_chunk_executor.controller_switcher.time.monotonic', lambda: 100.6)
    coordinator.update_velocity_shaping_state(False)
    assert coordinator._velocity_shaping_client.call_async.call_count == 2


def test_direct_enable_request_cannot_bypass_activation_block():
    coordinator = lifecycle_coordinator()
    coordinator._activation_blocked = True
    coordinator._request_enable_service(
        coordinator._velocity_shaping_client, True, 'velocity shaping'
    )
    coordinator._velocity_shaping_client.call_async.assert_not_called()


def test_controller_reload_records_inactive_state_for_activation_retry():
    coordinator = lifecycle_coordinator()
    coordinator._reload_states = {'arm': 'finalized'}
    coordinator._reload_next = Mock()
    future = Future()
    future.set_result(types.SimpleNamespace(ok=True))
    coordinator._configure_done(future, 'arm')
    assert coordinator._reload_states['arm'] == 'inactive'


def test_enable_request_timeout_releases_state_machine_and_retries():
    coordinator = lifecycle_coordinator()
    coordinator._controllers = ('arm',)
    coordinator._states = {'arm': 'active'}
    coordinator._last_state_update = time.monotonic()
    coordinator._startup_probe_pending = False
    coordinator._desired_active = True
    coordinator._desired_diff_ik = False
    coordinator._velocity_shaping_feedback_required = True
    coordinator._velocity_shaping_feedback_received = True
    coordinator._operation_kind = 'enable_velocity shaping'
    coordinator._operation_started = time.monotonic() - 10.0
    coordinator._velocity_shaping_requested = True
    coordinator._velocity_shaping_request_deadline = time.monotonic() - 1.0
    coordinator._next_retry = 0.0

    coordinator.poll()

    assert coordinator._operation_kind is None
    assert coordinator._velocity_shaping_requested is None
    assert not coordinator._velocity_shaping_enabled
    assert coordinator._next_retry > time.monotonic()


def test_late_enable_response_after_timeout_is_ignored():
    coordinator = lifecycle_coordinator()
    coordinator.poll = Mock()
    coordinator._operation_kind = 'enable_velocity shaping'
    coordinator._enable_request_generation = 2
    coordinator._desired_active = False
    coordinator._desired_diff_ik = False
    coordinator._warn = Mock()
    coordinator._velocity_shaping_enabled = False
    coordinator._velocity_shaping_feedback_required = True
    coordinator._velocity_shaping_feedback_received = False
    coordinator._enable_service_done(
        types.SimpleNamespace(
            result=lambda: types.SimpleNamespace(success=True, message='armed')
        ),
        'velocity shaping',
        True,
        1,
    )
    assert coordinator._operation_kind == 'enable_velocity shaping'
    assert not coordinator._velocity_shaping_enabled
    coordinator._enable_service_done(
        types.SimpleNamespace(
            result=lambda: types.SimpleNamespace(success=True, message='armed')
        ),
        'velocity shaping',
        True,
        2,
    )
    assert coordinator._operation_kind is None
