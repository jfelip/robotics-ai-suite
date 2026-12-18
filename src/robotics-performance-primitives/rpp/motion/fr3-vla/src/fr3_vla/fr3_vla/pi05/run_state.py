# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Operator-visible state of the Pi0.5 runtime."""

from enum import Enum


class RunState(Enum):
    """Runtime state shown by the console; the value is its panel text."""

    LOADING = "loading model"
    IDLE = "idle"
    HOMING = "homing FR3"
    ENGAGING = "engaging controller"
    STARTING = "starting inference"
    RUNNING = "running inference"
    PAUSED = "paused (holding)"
    STOPPING = "stopping"
    RECOVERING = "recovering FCI"
