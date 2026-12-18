# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Unit tests for TaskInterface and dynamic plugin loading."""

from typing import Any, Dict, List, Optional

import pytest
from rpp_env_core.task_interface import (
    load_task_plugin,
    ResetWorldAction,
    SetBodyPoseAction,
    TaskAction,
    TaskEvaluation,
    TaskInterface,
)


class DummyTask(TaskInterface):
    """Minimal TaskInterface implementation for testing."""

    def reset(
        self,
        seed: Optional[int] = None,
        robot_name: str = '',
    ) -> List[TaskAction]:
        return [
            ResetWorldAction(),
            SetBodyPoseAction(body_name='target', pos=(0.1, 0.2, 0.3)),
        ]

    def evaluate(
        self,
        sim_state: Dict[str, Any],
        wrenches: Dict[str, Any],
        elapsed_s: float,
    ) -> TaskEvaluation:
        self._last_eval = TaskEvaluation(
            status='succeeded',
            score=100.0,
            done=True,
            success=True,
            elapsed_s=elapsed_s,
            breakdown={'bonus': 100.0},
        )
        return self._last_eval


def test_load_task_plugin_rejects_bad_specs() -> None:
    """Malformed specs or non-TaskInterface symbols raise clear errors."""
    with pytest.raises(ValueError, match='module.path:ClassName'):
        load_task_plugin('no_colon_spec')
    with pytest.raises(TypeError, match='TaskInterface'):
        load_task_plugin('rpp_env_core.task_interface:TaskEvaluation')


def test_task_lifecycle_and_serialization() -> None:
    """Task reset returns declarative actions and evaluate serializes cleanly."""
    task = DummyTask(params={'seed': 7})
    assert not task.is_done()
    assert task.get_status()['status'] == 'idle'

    actions = task.reset(seed=7, robot_name='ur5e')
    assert len(actions) == 2
    assert isinstance(actions[0], ResetWorldAction)
    assert isinstance(actions[1], SetBodyPoseAction)

    ev = task.evaluate({'bodies': {}, 'contacts': []}, {}, elapsed_s=1.5)
    assert task.is_done()
    payload = ev.to_dict()
    assert payload['score'] == 100.0
    assert payload['success'] is True
    assert payload['elapsed_s'] == 1.5


def test_task_runner_contact_force_and_reset_action_dispatch() -> None:
    """Verify contact wrench projection, service request fields, and error propagation."""
    import threading
    from types import SimpleNamespace

    from rpp_env_core.task_interface import (
        AttachBodyAction,
        SetBodyJointsAction,
    )
    from rpp_env_core.task_runner_node import (
        TaskRunnerNode,
        _sim_state_to_dict,
    )

    def _vec(x, y, z):
        return SimpleNamespace(x=x, y=y, z=z)

    def _quat(x, y, z, w):
        return SimpleNamespace(x=x, y=y, z=z, w=w)

    msg = SimpleNamespace(
        objects=[
            SimpleNamespace(
                body_id=5,
                name='panda_umi',
                links=[SimpleNamespace(name='base', pose=SimpleNamespace(
                    position=_vec(0.0, 0.0, 0.0), orientation=_quat(0.0, 0.0, 0.0, 1.0)
                ))],
            ),
            SimpleNamespace(
                body_id=9,
                name='apple_1',
                links=[SimpleNamespace(name='apple', pose=SimpleNamespace(
                    position=_vec(0.3, 0.1, 0.04), orientation=_quat(0.0, 0.0, 0.0, 1.0)
                ))],
            ),
        ],
        contacts=[
            SimpleNamespace(
                body_a='panda_umi',
                link_a='finger',
                body_b='apple_1',
                link_b='apple',
                normal=_vec(0.0, 0.0, 1.0),
                wrench=SimpleNamespace(force=_vec(3.0, 4.0, -5.0)),
            ),
        ],
    )
    state_dict, body_ids = _sim_state_to_dict(msg)
    assert body_ids == {'panda_umi': 5, 'apple_1': 9}
    assert state_dict['contacts'][0]['normal_force'] == pytest.approx(5.0)

    calls = []

    class _FakeFuture:
        def __init__(self, result):
            self._result = result

        def add_done_callback(self, cb):
            cb(self)

        def exception(self):
            return None

        def result(self):
            return self._result

    class _FakeClient:
        def __init__(self, name, result, available=True):
            self.name = name
            self.result = result
            self.available = available

        def wait_for_service(self, timeout_sec):
            del timeout_sec
            return self.available

        def call_async(self, req):
            calls.append((self.name, req))
            return _FakeFuture(self.result)

    node = TaskRunnerNode.__new__(TaskRunnerNode)
    node._state_lock = threading.Lock()
    node._body_ids = body_ids
    node._robot_name = 'panda_umi'
    node._resetting = False
    node._trial_start_monotonic = 0.0
    node._reset_sim_cli = _FakeClient('reset', SimpleNamespace())
    node._set_pose_cli = _FakeClient('set_body_pose', SimpleNamespace(success=True))
    node._set_joints_cli = _FakeClient('set_body_joints', SimpleNamespace(response_string='OK'))
    node._attach_cli = _FakeClient('attach_body', SimpleNamespace(success=True))
    node._detach_cli = _FakeClient('detach_body', SimpleNamespace(success=True))
    node.get_logger = lambda: SimpleNamespace(error=lambda _msg: None)

    node._execute_action(ResetWorldAction())
    node._execute_action(SetBodyPoseAction(body_name='apple_1', pos=(0.1, 0.2, 0.3)))
    node._execute_action(SetBodyJointsAction(body_name='panda_umi', joint_values=(0.1, 0.2)))
    node._execute_action(AttachBodyAction(
        parent_body='panda_umi', parent_link='ee', child_body='apple_1', child_link='apple',
    ))

    assert [name for name, _ in calls] == [
        'reset', 'set_body_pose', 'set_body_joints', 'attach_body',
    ]
    assert calls[1][1].body_name == 'apple_1'
    assert calls[2][1].body_id == 5
    assert list(calls[2][1].joint_indices) == [0, 1]
    assert calls[3][1].parent_body_name == 'panda_umi'

    # Failure in a simulator service must propagate to /task/reset response.
    node._set_pose_cli = _FakeClient(
        'set_body_pose', SimpleNamespace(success=False, response_string='body missing')
    )
    node._task = DummyTask()
    resp = SimpleNamespace(success=True, message='')
    out = node._on_reset(SimpleNamespace(), resp)
    assert out.success is False
    assert 'body missing' in out.message

    # Successful reset clears cached observations and freezes terminal evaluations.
    node._set_pose_cli = _FakeClient('set_body_pose', SimpleNamespace(success=True))
    node._latest_state = state_dict
    node._wrenches = {'/ft': {'force': [1.0, 0.0, 0.0]}}
    node._terminal_eval = TaskEvaluation(
        status='timeout', score=0.0, done=True, success=False, elapsed_s=10.0
    )
    ok_resp = SimpleNamespace(success=False, message='')
    out_ok = node._on_reset(SimpleNamespace(), ok_resp)
    assert out_ok.success is True
    assert node._latest_state is None
    assert node._wrenches == {}
    assert node._terminal_eval is None

    published = []

    class _FakePub:
        def get_subscription_count(self):
            return 1

        def publish(self, msg):
            published.append(msg)

    eval_calls = []

    class _CountingTask(TaskInterface):
        def reset(self, seed=None, robot_name=''):
            return []

        def evaluate(self, sim_state, wrenches, elapsed_s):
            eval_calls.append(elapsed_s)
            return TaskEvaluation(
                status='timeout', score=0.0, done=True, success=False, elapsed_s=elapsed_s
            )

    node._task = _CountingTask()
    node._status_pub = _FakePub()
    node._score_pub = _FakePub()
    # No post-reset observation yet: timer does not evaluate.
    node._on_eval_timer()
    assert eval_calls == []
    # First post-reset observation evaluates and latches terminal result.
    node._latest_state = state_dict
    node._on_eval_timer()
    node._on_eval_timer()
    assert len(eval_calls) == 1
    assert len(published) == 4
