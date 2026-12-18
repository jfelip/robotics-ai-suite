# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import viser
import numpy as np
from typing import Dict, Any, List, Tuple

class ConstraintVisualizer:
    def __init__(self, server: viser.ViserServer):
        self._server = server
        # topic -> constraint_name -> {'line': handle, 'robot': handle, 'obstacle': handle}
        self._handles: Dict[str, Dict[str, Dict[str, viser.SceneNodeHandle]]] = {}

    def update(self, topic: str, msg: Any):
        """
        Update visualization of constraint influence lines and witness points.
        
        Args:
            topic: Topic name
            msg: ConstraintInfluenceArray message
        """
        if topic not in self._handles:
            self._handles[topic] = {}
            
        active_constraints = set()
        
        for info in msg.influences:
            name = info.name
            active_constraints.add(name)
            
            # Check if this is a collision violation (distance <= 0)
            is_violation = info.distance <= 0
            is_near_violation = info.distance > 0 and info.distance < 0.01  # Within 1cm
            
            # Compute color based on influence and violation status
            if is_violation:
                # COLLISION! Use magenta/purple to make it stand out
                color = (255, 0, 255)  # Magenta
                line_width = 6.0
                sphere_radius = 0.01  # 10mm - larger to be visible
            elif is_near_violation:
                # Very close - use bright red
                color = (255, 0, 0)  # Pure red
                line_width = 5.0
                sphere_radius = 0.007
            else:
                # Normal influence coloring: yellow (far) to red (close)
                # influence=0: yellow (255, 255, 0)
                # influence=1: red (255, 0, 0)
                g = int(255 * (1.0 - info.influence))
                color = (255, g, 0)
                # Line thickness based on influence
                line_width = 2.0 + 3.0 * info.influence  # 2-5 pixels
                # Sphere radius based on influence
                sphere_radius = 0.003 + 0.002 * info.influence  # 3-5mm
            
            # Get witness points
            robot_pt = np.array([info.robot_point.x, info.robot_point.y, info.robot_point.z])
            obstacle_pt = np.array([info.obstacle_point.x, info.obstacle_point.y, info.obstacle_point.z])
            
            positions = np.array([robot_pt, obstacle_pt])
            
            # Initialize handle dict for this constraint if needed
            if name not in self._handles[topic]:
                self._handles[topic][name] = {}
            
            handles = self._handles[topic][name]
            
            # --- Update/Create Line ---
            if 'line' in handles:
                try:
                    handles['line'].positions = positions
                    handles['line'].color = color
                    handles['line'].line_width = line_width
                except Exception:
                    # Handle might be invalid, recreate
                    del handles['line']
            
            if 'line' not in handles:
                try:
                    handles['line'] = self._server.scene.add_spline_catmull_rom(
                        f"/constraint_influences/{topic}/{name}/line",
                        positions=positions,
                        color=color,
                        line_width=line_width,
                    )
                except Exception:
                    pass
            
            # --- Update/Create Robot Witness Point Sphere ---
            robot_sphere_color = (255, 0, 255) if is_violation else (255, 255, 0)
            if 'robot' in handles:
                try:
                    handles['robot'].position = robot_pt
                    handles['robot'].color = robot_sphere_color
                    handles['robot'].radius = sphere_radius
                except Exception:
                    del handles['robot']
            
            if 'robot' not in handles:
                try:
                    handles['robot'] = self._server.scene.add_icosphere(
                        f"/constraint_influences/{topic}/{name}/robot_point",
                        radius=sphere_radius,
                        color=robot_sphere_color,
                        position=robot_pt,
                    )
                except Exception:
                    pass
            
            # --- Update/Create Obstacle Witness Point Sphere ---
            obstacle_sphere_color = (255, 0, 255) if is_violation else (0, 255, 255)
            if 'obstacle' in handles:
                try:
                    handles['obstacle'].position = obstacle_pt
                    handles['obstacle'].color = obstacle_sphere_color
                    handles['obstacle'].radius = sphere_radius
                except Exception:
                    del handles['obstacle']
            
            if 'obstacle' not in handles:
                try:
                    handles['obstacle'] = self._server.scene.add_icosphere(
                        f"/constraint_influences/{topic}/{name}/obstacle_point",
                        radius=sphere_radius,
                        color=obstacle_sphere_color,
                        position=obstacle_pt,
                    )
                except Exception:
                    pass

        # Remove constraints that are no longer active
        to_remove = []
        for name in self._handles[topic]:
            if name not in active_constraints:
                to_remove.append(name)
        
        for name in to_remove:
            for handle in self._handles[topic][name].values():
                try:
                    handle.remove()
                except Exception:
                    pass
            del self._handles[topic][name]

    def remove(self, topic: str):
        """Remove visualization for a topic."""
        if topic in self._handles:
            for name_handles in self._handles[topic].values():
                for handle in name_handles.values():
                    try:
                        handle.remove()
                    except Exception:
                        pass
            del self._handles[topic]

    def clear(self):
        """Clear all visualizations."""
        for topic in list(self._handles.keys()):
            self.remove(topic)
