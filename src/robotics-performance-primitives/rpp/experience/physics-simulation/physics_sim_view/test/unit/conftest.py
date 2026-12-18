# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import sys
from unittest.mock import MagicMock

# Mock ROS client modules used by visualization-only unit tests.
rclpy = MagicMock()
sys.modules["rclpy"] = rclpy
for module in ("node", "qos", "duration", "time", "event_handler", "logging"):
    sys.modules[f"rclpy.{module}"] = MagicMock()

for package in ("std_msgs", "sensor_msgs", "geometry_msgs"):
    package_mock = MagicMock()
    sys.modules[package] = package_mock
    sys.modules[f"{package}.msg"] = package_mock

sys.modules["tf2_ros"] = MagicMock()

for module in (
    "launch",
    "launch_ros",
    "launch_ros.actions",
    "launch_testing",
    "launch_testing.actions",
    "ament_index_python",
    "ament_index_python.packages",
):
    sys.modules[module] = MagicMock()

# Mock urdf_parser_py if not installed
try:
    import urdf_parser_py
except ImportError:
    sys.modules["urdf_parser_py"] = MagicMock()
    sys.modules["urdf_parser_py.urdf"] = MagicMock()
