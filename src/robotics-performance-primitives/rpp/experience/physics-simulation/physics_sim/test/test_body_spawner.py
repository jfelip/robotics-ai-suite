# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

from types import SimpleNamespace

import pytest

pytest.importorskip('rclpy')

from physics_sim_py.BodySpawner import ObjectSpawner, find_ros_resource


class _CompletedFuture:
    def __init__(self, response):
        self.response = response

    def done(self):
        return True

    def result(self):
        return self.response


def test_find_ros_resource_returns_empty_for_empty_urdf():
    assert find_ros_resource('') == ''
    assert find_ros_resource(None) == ''


def test_send_request_rejects_failed_body_creation(monkeypatch):
    spawner = ObjectSpawner.__new__(ObjectSpawner)
    response = SimpleNamespace(body_id=-1, response_string='Cannot load URDF file.')
    spawner.cli = SimpleNamespace(
        call_async=lambda request: _CompletedFuture(response),
    )
    spawner.get_logger = lambda: SimpleNamespace(
        info=lambda *args, **kwargs: None,
    )

    monkeypatch.setattr('rclpy.ok', lambda: True)
    monkeypatch.setattr('rclpy.spin_once', lambda node: None)

    with pytest.raises(RuntimeError, match='Cannot load URDF file'):
        spawner.send_request(object())