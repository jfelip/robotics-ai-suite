# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

from typing import List, Optional
from controller_manager_msgs.srv import ListControllers, SwitchController, ListHardwareComponents
from rclpy.node import Node
from rclpy.task import Future

class ControllerManagerClient:
    def __init__(self, node: Node, namespace: str = ""):
        self._node = node
        self._ns = namespace
        
        # Service Clients
        # Assuming standard controller_manager paths
        prefix = f"{namespace}/controller_manager" if namespace else "/controller_manager"
        self._list_client = node.create_client(ListControllers, f"{prefix}/list_controllers")
        self._switch_client = node.create_client(SwitchController, f"{prefix}/switch_controller")
        self._list_hw_client = node.create_client(ListHardwareComponents, f"{prefix}/list_hardware_components")

    def is_available(self) -> bool:
        return self._list_client.service_is_ready()

    def list_controllers(self) -> Optional[Future]:
        if not self._list_client.service_is_ready():
            return None
        
        req = ListControllers.Request()
        return self._list_client.call_async(req)

    def list_hardware_components(self) -> Optional[Future]:
        if not self._list_hw_client.service_is_ready():
            return None
            
        req = ListHardwareComponents.Request()
        return self._list_hw_client.call_async(req)

    def switch_controller(self, start_controllers: List[str], stop_controllers: List[str], 
                         strictness: int = SwitchController.Request.BEST_EFFORT) -> Optional[Future]:
        if not self._switch_client.service_is_ready():
            return None
            
        req = SwitchController.Request()
        req.start_controllers = start_controllers
        req.stop_controllers = stop_controllers
        req.strictness = strictness
        req.start_asap = True
        
        return self._switch_client.call_async(req)
