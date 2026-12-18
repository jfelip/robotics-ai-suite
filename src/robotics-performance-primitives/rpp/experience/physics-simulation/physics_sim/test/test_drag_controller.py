# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""The viewer drag spring: force law, limits, damping and expiry."""

import numpy as np
from physics_sim_py.drag_controller import DragController, DragParams, quat_xyzw_to_matrix
import pytest

IDENTITY = (0.0, 0.0, 0.0, 1.0)


def controller(**overrides):
    params = DragParams(stiffness=200.0, max_accel=30.0, timeout=0.5,
                        gravity_compensation=False)
    for key, value in overrides.items():
        setattr(params, key, value)
    return DragController(params)


def test_quaternion_rotation_matrix():
    np.testing.assert_allclose(quat_xyzw_to_matrix(IDENTITY), np.eye(3))
    half = np.sqrt(0.5)
    rot_z90 = quat_xyzw_to_matrix((0.0, 0.0, half, half))
    np.testing.assert_allclose(rot_z90 @ [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], atol=1e-12)


def test_no_drag_gives_no_force():
    assert controller().compute((0, 0, 0), IDENTITY, 1.0, 0.004) is None


def test_command_reports_a_new_drag_only_for_another_grab():
    drag = controller()
    assert drag.command('box', 'base', (0, 0, 0), (1, 0, 0), 1.0, 0.0)
    assert not drag.command('box', 'base', (0, 0, 0), (2, 0, 0), 1.0, 0.1)
    assert drag.command('box', 'base', (0.1, 0, 0), (2, 0, 0), 1.0, 0.2)
    assert drag.command('box', 'lid', (0.1, 0, 0), (2, 0, 0), 1.0, 0.3)


def test_spring_force_scales_with_mass_and_stretch():
    drag = controller()
    drag.command('box', 'base', (0, 0, 0), (0.1, 0, 0), 1.0, 0.0)
    force, point = drag.compute((0, 0, 0), IDENTITY, 2.0, 0.004)
    np.testing.assert_allclose(point, [0, 0, 0])
    np.testing.assert_allclose(force, [2.0 * 200.0 * 0.1, 0, 0])


def test_stiffness_scale_multiplies_and_nonpositive_means_one():
    drag = controller()
    drag.command('box', 'base', (0, 0, 0), (0.01, 0, 0), 0.5, 0.0)
    force, _ = drag.compute((0, 0, 0), IDENTITY, 1.0, 0.004)
    assert force[0] == pytest.approx(0.5 * 200.0 * 0.01)
    drag.command('box', 'base', (0, 0, 0), (0.01, 0, 0), 0.0, 0.1)
    force, _ = drag.compute((0, 0, 0), IDENTITY, 1.0, 0.004)
    assert force[0] == pytest.approx(200.0 * 0.01)


def test_force_is_bounded_by_the_acceleration_limit():
    drag = controller()
    drag.command('box', 'base', (0, 0, 0), (5.0, 0, 0), 1.0, 0.0)
    force, _ = drag.compute((0, 0, 0), IDENTITY, 3.0, 0.004)
    assert np.linalg.norm(force) == pytest.approx(3.0 * 30.0)


def test_gravity_compensation_lifts_the_weight():
    drag = controller(gravity_compensation=True)
    drag.command('box', 'base', (0, 0, 0), (0, 0, 0), 1.0, 0.0)
    force, _ = drag.compute((0, 0, 0), IDENTITY, 2.0, 0.004)
    np.testing.assert_allclose(force, [0, 0, 2.0 * 9.81])


def test_motion_toward_the_target_is_damped():
    drag = controller()
    drag.command('box', 'base', (0, 0, 0), (0.1, 0, 0), 1.0, 0.0)
    first, _ = drag.compute((0.0, 0, 0), IDENTITY, 1.0, 0.01)
    moving, _ = drag.compute((0.01, 0, 0), IDENTITY, 1.0, 0.01)
    spring_only = 200.0 * 0.09
    assert moving[0] < spring_only
    assert first[0] == pytest.approx(200.0 * 0.1)


def test_anchor_follows_the_link_orientation():
    drag = controller()
    drag.command('box', 'base', (0.1, 0, 0), (0, 0.1, 1.0), 1.0, 0.0)
    half = np.sqrt(0.5)
    _, point = drag.compute((0, 0, 1.0), (0, 0, half, half), 1.0, 0.004)
    np.testing.assert_allclose(point, [0, 0.1, 1.0], atol=1e-12)


def test_drag_expires_without_commands_and_release_clears_it():
    drag = controller()
    drag.command('box', 'base', (0, 0, 0), (1, 0, 0), 1.0, 10.0)
    assert not drag.expired(10.4)
    assert drag.expired(10.6)
    drag.release()
    assert drag.drag is None
    assert not drag.expired(20.0)
