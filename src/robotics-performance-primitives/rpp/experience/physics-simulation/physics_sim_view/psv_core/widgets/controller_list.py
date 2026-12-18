# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import viser
from typing import List, Dict, Any
from controller_manager_msgs.msg import ControllerState, HardwareComponentState

# State symbols for hardware interfaces
STATE_SYMBOLS = {
    'claimed': '🟢',      # Green circle - interface is claimed by active controller
    'available': '⚪',    # White circle - interface available but not claimed
    'inactive': '🟡',     # Yellow circle - hardware inactive
    'unconfigured': '🔴', # Red circle - hardware unconfigured
    'unknown': '❓',      # Question mark - unknown state
}

class ControllerListWidget:
    def __init__(self, server: viser.ViserServer, switch_callback):
        self._server = server
        self._switch_callback = switch_callback # fn(start, stop)
        self._folder = server.gui.add_folder("Controller Manager")
        
        with self._folder:
            self._refresh_label = server.gui.add_text("Update Time", initial_value="-", disabled=True)
            
            # Legend folder
            with server.gui.add_folder("Legend", expand_by_default=False):
                server.gui.add_markdown(
                    f"{STATE_SYMBOLS['claimed']} Claimed (active controller)\n\n"
                    f"{STATE_SYMBOLS['available']} Available (not claimed)\n\n"
                    f"{STATE_SYMBOLS['inactive']} Inactive hardware\n\n"
                    f"{STATE_SYMBOLS['unconfigured']} Unconfigured/Error"
                )
        
        self._hw_groups = {}  # hw_name -> folder handle
        self._hw_labels = {}  # full_interface_name -> markdown handle
        self._known_controllers = {} # name -> state

    def update_list(self, controllers: List[ControllerState], hardware_interfaces: List[HardwareComponentState], refresh_time: float):
        """Update the GUI with the list of controllers and hardware interfaces."""
        
        # Update refresh time in ms
        self._refresh_label.value = f"{refresh_time*1000:.1f} ms"

        # Update known states
        for c in controllers:
            self._known_controllers[c.name] = c.state

        # --- Hardware Interfaces grouped by hardware component ---
        # Group command interfaces by hardware name, using is_claimed and is_available from the interface itself
        grouped_interfaces = {}  # hw_name -> [(cmd_name, full_name, hw_state, is_claimed, is_available), ...]
        for hw in hardware_interfaces:
            hw_state = hw.state.label if hw.state else "unknown"
            if hw.name not in grouped_interfaces:
                grouped_interfaces[hw.name] = []
            for cmd_iface in hw.command_interfaces:
                full_name = f"{hw.name}/{cmd_iface.name}"
                grouped_interfaces[hw.name].append((
                    cmd_iface.name, 
                    full_name, 
                    hw_state, 
                    cmd_iface.is_claimed, 
                    cmd_iface.is_available
                ))
        
        # Sort interfaces within each group
        for hw_name in grouped_interfaces:
            grouped_interfaces[hw_name].sort(key=lambda x: x[0])
        
        # Track current interface names
        current_interface_names = set()
        for hw_name, ifaces in grouped_interfaces.items():
            for cmd_name, full_name, hw_state, is_claimed, is_available in ifaces:
                current_interface_names.add(full_name)
        
        # Remove stale labels
        for iface_name in list(self._hw_labels.keys()):
            if iface_name not in current_interface_names:
                self._hw_labels[iface_name].remove()
                del self._hw_labels[iface_name]
        
        # Remove stale groups
        current_hw_names = set(grouped_interfaces.keys())
        for hw_name in list(self._hw_groups.keys()):
            if hw_name not in current_hw_names:
                self._hw_groups[hw_name].remove()
                del self._hw_groups[hw_name]
        
        # Create or update groups and labels
        with self._folder:
            for hw_name in sorted(grouped_interfaces.keys()):
                # Create group folder if needed
                if hw_name not in self._hw_groups:
                    self._hw_groups[hw_name] = self._server.gui.add_folder(hw_name, expand_by_default=False)
                
                with self._hw_groups[hw_name]:
                    for cmd_name, full_name, hw_state, is_claimed, is_available in grouped_interfaces[hw_name]:
                        
                        # Determine symbol based on state (using interface's own is_claimed/is_available)
                        if hw_state in ["unconfigured", "finalized"]:
                            symbol = STATE_SYMBOLS['unconfigured']
                        elif hw_state == "inactive":
                            symbol = STATE_SYMBOLS['inactive']
                        elif is_claimed:
                            symbol = STATE_SYMBOLS['claimed']
                        elif is_available:
                            symbol = STATE_SYMBOLS['available']
                        else:
                            symbol = STATE_SYMBOLS['unknown']
                        
                        # Use sub tag for smaller text, show only cmd_name (not full path)
                        label_text = f"<sub>{symbol} {cmd_name}</sub>"
                        
                        if full_name not in self._hw_labels:
                            # Create new markdown label
                            md = self._server.gui.add_markdown(label_text)
                            self._hw_labels[full_name] = md
                        else:
                            # Update existing label
                            md = self._hw_labels[full_name]
                            if md.content != label_text:
                                md.content = label_text
