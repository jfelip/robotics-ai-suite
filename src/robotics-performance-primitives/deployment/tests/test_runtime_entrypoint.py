# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import json
from unittest.mock import Mock, patch

import pytest

from deployment.operate import runtime


def test_runtime_executes_array_and_derives_middleware_environment(monkeypatch):
    data = {
        "schema_version": 1,
        "environment": {"ROS_DOMAIN_ID": "219", "ROS_HOME": "/tmp/ros"},
        "services": {"mode-manager": {
            "argv": ["ros2", "run", "object_manipulation_primitives", "mode_orchestrator"],
        }},
    }
    monkeypatch.setattr(runtime.sys, "argv", ["runtime.py", "mode-manager"])
    monkeypatch.setenv("ROS_DOMAIN_ID", "131")
    monkeypatch.setenv("AMENT_PREFIX_PATH", "/opt/rpp")
    with patch.object(runtime, "Path", return_value=Mock(read_text=lambda: json.dumps(data))), \
            patch.object(runtime.os, "execvpe") as execute:
        runtime.main()
    program, argv, environment = execute.call_args.args
    assert program == "ros2"
    assert argv == data["services"]["mode-manager"]["argv"]
    assert environment["ROS_DOMAIN_ID"] == "219"
    assert environment["ROS_HOME"] == "/tmp/ros"
    assert environment["AMENT_PREFIX_PATH"] == "/opt/rpp"


def test_runtime_rejects_unknown_schema_before_exec(monkeypatch):
    monkeypatch.setattr(runtime.sys, "argv", ["runtime.py", "mode-manager"])
    with patch.object(runtime, "Path", return_value=Mock(read_text=lambda: '{"schema_version": 2}')), \
            patch.object(runtime.os, "execvpe") as execute:
        with pytest.raises(SystemExit, match="Unsupported"):
            runtime.main()
    execute.assert_not_called()
