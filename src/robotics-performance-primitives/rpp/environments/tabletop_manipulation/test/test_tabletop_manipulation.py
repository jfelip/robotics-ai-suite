# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Unit tests for generic tabletop manipulation tasks."""

from rpp_env_core.task_interface import ResetWorldAction
from tabletop_manipulation.tasks import BucketSortTask, CubeInBowlTask


def _sim_state(positions):
    return {
        'bodies': {
            name: {'links': {'base': {'pos': list(pos)}}}
            for name, pos in positions.items()
        }
    }


def test_bucket_sort_scores_objects_inside_target_bucket() -> None:
    task = BucketSortTask({
        'target_objects': ['apple_1', 'apple_2'],
        'target_bucket': 'bucket_blue',
        'area_size_xy': [0.28, 0.28],
        'require_all': True,
    })
    actions = task.reset(seed=7, robot_name='panda_umi')
    assert actions == [ResetWorldAction()]

    res_none = task.evaluate(
        _sim_state({
            'bucket_blue': (0.25, -0.51, 0.06),
            'apple_1': (0.30, 0.15, 0.038),
            'apple_2': (0.55, 0.10, 0.038),
        }),
        wrenches={},
        elapsed_s=1.0,
    )
    assert not res_none.success
    assert res_none.score == 0.0

    res_one = task.evaluate(
        _sim_state({
            'bucket_blue': (0.25, -0.51, 0.06),
            'apple_1': (0.26, -0.50, 0.08),
            'apple_2': (0.55, 0.10, 0.038),
        }),
        wrenches={},
        elapsed_s=2.0,
    )
    assert not res_one.success
    assert res_one.score == 0.5

    res_both = task.evaluate(
        _sim_state({
            'bucket_blue': (0.25, -0.51, 0.06),
            'apple_1': (0.26, -0.50, 0.08),
            'apple_2': (0.22, -0.53, 0.09),
        }),
        wrenches={},
        elapsed_s=3.0,
    )
    assert res_both.success
    assert res_both.done
    assert res_both.score == 1.0


def test_bucket_sort_handles_missing_bucket() -> None:
    task = BucketSortTask({'time_limit_s': 10.0})
    res = task.evaluate({'bodies': {}}, wrenches={}, elapsed_s=0.5)
    assert not res.success
    assert not res.done
    assert res.score == 0.0

    res_timeout = task.evaluate({'bodies': {}}, wrenches={}, elapsed_s=10.5)
    assert not res_timeout.success
    assert res_timeout.done
    assert res_timeout.status == 'timeout'


def test_cube_in_bowl_scores_approach_and_containment() -> None:
    task = CubeInBowlTask({'time_limit_s': 10.0})
    actions = task.reset(seed=1, robot_name='panda_umi')
    assert actions == [ResetWorldAction()]

    res_missing_timeout = task.evaluate({'bodies': {}}, wrenches={}, elapsed_s=12.0)
    assert not res_missing_timeout.success
    assert res_missing_timeout.done
    assert res_missing_timeout.status == 'timeout'

    res_far = task.evaluate(
        _sim_state({
            'teal_bowl': (0.42, 0.40, 0.038),
            'red_cube': (0.42, 0.0, 0.002),
        }),
        wrenches={},
        elapsed_s=1.0,
    )
    assert not res_far.success
    assert 0.0 < res_far.score < 0.8

    res_inside = task.evaluate(
        _sim_state({
            'teal_bowl': (0.42, 0.40, 0.038),
            'red_cube': (0.43, 0.39, 0.05),
        }),
        wrenches={},
        elapsed_s=2.0,
    )
    assert res_inside.success
    assert res_inside.done
    assert res_inside.score == 1.0
