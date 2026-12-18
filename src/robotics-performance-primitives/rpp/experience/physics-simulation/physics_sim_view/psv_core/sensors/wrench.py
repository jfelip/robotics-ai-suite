# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import viser
import viser.uplot
import numpy as np
from typing import Any, Optional
from collections import deque


class WrenchVisualizer:
    def __init__(self, server: viser.ViserServer):
        self._server = server
        self._handles = {}
        self._uplot_handles = {} # name -> {'force': handle, 'torque': handle}
        self._history = {} # name -> {'t': deque, 'force': deque, 'torque': deque}
        self._max_history = 100
        self._start_time = {} # name -> start_time_sec
        self._gui_folders = {} # name -> folder handle
        self._last_plot_update = {}  # name -> timestamp (throttle uplot updates to 10Hz)

    def update(self, name: str, msg: Any, transform: Optional[np.ndarray]):
        """Update wrench visualization (force and torque arrows + plots)."""
        # Extract force vector
        fx = msg.wrench.force.x
        fy = msg.wrench.force.y
        fz = msg.wrench.force.z

        force_vec = np.array([fx, fy, fz])
        force_mag = np.linalg.norm(force_vec)

        # Extract torque vector
        tx = msg.wrench.torque.x
        ty = msg.wrench.torque.y
        tz = msg.wrench.torque.z
        
        torque_vec = np.array([tx, ty, tz])
        torque_mag = np.linalg.norm(torque_vec)

        if transform is not None:
            # Start point is the transform origin
            start = transform[:3, 3]
            rotation = transform[:3, :3]

            # Visualize Force
            if force_mag > 1e-3:
                # Scale force for visualization
                scale = 0.1 
                # Transform vector to world frame (it's a vector, so only rotate)
                force_world = rotation @ force_vec
                end = start + force_world * scale

                # Create line segment (1, 2, 3)
                points = np.array([[start, end]])
                
                key = f"{name}_force"
                if key in self._handles:
                    # Update existing handle (avoids recreating the viser scene node)
                    self._handles[key].points = points
                else:
                    self._handles[key] = self._server.scene.add_line_segments(
                        f"/sensors/wrench/{name}/force",
                        points=points,
                        colors=(255, 0, 0),  # Red for force
                        line_width=3.0,
                    )
            else:
                if f"{name}_force" in self._handles:
                    self._handles[f"{name}_force"].remove()
                    del self._handles[f"{name}_force"]

            # Visualize Torque
            if torque_mag > 1e-3:
                scale = 0.1
                torque_world = rotation @ torque_vec
                end = start + torque_world * scale
                
                points = np.array([[start, end]])

                key = f"{name}_torque"
                if key in self._handles:
                    # Update existing handle (avoids recreating the viser scene node)
                    self._handles[key].points = points
                else:
                    self._handles[key] = self._server.scene.add_line_segments(
                        f"/sensors/wrench/{name}/torque",
                        points=points,
                        colors=(0, 0, 255),  # Blue for torque
                        line_width=2.0,
                    )
            else:
                if f"{name}_torque" in self._handles:
                    self._handles[f"{name}_torque"].remove()
                    del self._handles[f"{name}_torque"]
        
        # Update Plots
        if name not in self._history:
            self._history[name] = {
                't': deque(maxlen=self._max_history),
                'force': deque(maxlen=self._max_history),
                'torque': deque(maxlen=self._max_history)
            }
            self._start_time[name] = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        
        if name not in self._uplot_handles:
            self._uplot_handles[name] = {}
        
        # Time
        current_time = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        t = current_time - self._start_time[name]

        self._history[name]['t'].append(t)
        self._history[name]['force'].append(force_vec)
        self._history[name]['torque'].append(torque_vec)
        
        # Throttle uplot data updates to 10Hz (deque → numpy copies are expensive)
        import time as _time
        now = _time.monotonic()
        if now - self._last_plot_update.get(name, 0.0) < 0.1:
            return
        self._last_plot_update[name] = now
        
        # Prepare data
        t_data = np.array(self._history[name]['t'])
        f_data = np.array(self._history[name]['force']) # (N, 3)
        tau_data = np.array(self._history[name]['torque']) # (N, 3)
        
        # Ensure GUI folder exists
        if name not in self._gui_folders:
            self._gui_folders[name] = self._server.gui.add_folder(f"Wrench: {name}")

        # Force Plot
        if 'force' not in self._uplot_handles[name]:
            with self._gui_folders[name]:
                self._uplot_handles[name]['force'] = self._server.gui.add_uplot(
                    title=f"Force: {name}",
                    data=(t_data, f_data[:, 0], f_data[:, 1], f_data[:, 2]),
                    series=[
                        viser.uplot.Series(label="t"),
                        viser.uplot.Series(label="x", stroke="red", width=2),
                        viser.uplot.Series(label="y", stroke="green", width=2),
                        viser.uplot.Series(label="z", stroke="blue", width=2),
                    ],
                    scales={
                        "x": viser.uplot.Scale(title="Time (s)"),
                        "y": viser.uplot.Scale(title="Force (N)", auto=True),
                    },
                    aspect=2.0
                )
        else:
            self._uplot_handles[name]['force'].data = (t_data, f_data[:, 0], f_data[:, 1], f_data[:, 2])

        # Torque Plot
        if 'torque' not in self._uplot_handles[name]:
            with self._gui_folders[name]:
                self._uplot_handles[name]['torque'] = self._server.gui.add_uplot(
                    title=f"Torque: {name}",
                    data=(t_data, tau_data[:, 0], tau_data[:, 1], tau_data[:, 2]),
                    series=[
                        viser.uplot.Series(label="t"),
                        viser.uplot.Series(label="x", stroke="red", width=2),
                        viser.uplot.Series(label="y", stroke="green", width=2),
                        viser.uplot.Series(label="z", stroke="blue", width=2),
                    ],
                    scales={
                        "x": viser.uplot.Scale(title="Time (s)"),
                        "y": viser.uplot.Scale(title="Torque (Nm)", auto=True),
                    },
                    aspect=2.0
                )
        else:
            self._uplot_handles[name]['torque'].data = (t_data, tau_data[:, 0], tau_data[:, 1], tau_data[:, 2])

    def remove(self, name: str):
        if f"{name}_force" in self._handles:
            self._handles[f"{name}_force"].remove()
            del self._handles[f"{name}_force"]
        if f"{name}_torque" in self._handles:
            self._handles[f"{name}_torque"].remove()
            del self._handles[f"{name}_torque"]
        
        if name in self._uplot_handles:
            # Handles are children of the folder, so removing the folder should be enough,
            # but let's be safe and remove them explicitly if needed.
            # Actually, removing the folder removes all children.
            pass
            del self._uplot_handles[name]
            
        if name in self._gui_folders:
            self._gui_folders[name].remove()
            del self._gui_folders[name]
