# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

from typing import List, Optional
from rclpy.task import Future
from psv_core.controllers.client import ControllerManagerClient

class ControllerManager:
    """
    Manages controller switching and state logic.
    """
    def __init__(self, client: ControllerManagerClient):
        self._client = client

    def switch_controllers(self, start_controllers: List[str], stop_controllers: List[str]) -> Optional[Future]:
        """
        Switch controllers.
        """
        if not self._client.is_available():
            return None
            
        return self._client.switch_controller(
            start_controllers=start_controllers,
            stop_controllers=stop_controllers,
            strictness=2 # BEST_EFFORT
        )
