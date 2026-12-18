# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import viser
import numpy as np
import time
from typing import Callable, Dict, Any, List, Optional
from geometry_msgs.msg import TwistStamped
from tf_utils.tf_utils import twist_from_pose_np_diff

class IKControlWidget:
    def __init__(self, server: viser.ViserServer, publish_callback: Callable[[str, TwistStamped], None], enable_callback: Optional[Callable[[bool, str], None]] = None, name: str = "IK Control"):
        self._server = server
        self._publish_callback = publish_callback
        self._enable_callback = enable_callback
        self.name = name
        self.handles: Dict[str, Any] = {}
        self._frame_changed = False
        self._targe_frame = None
        
        # Throttle GUI updates to reduce WebSocket traffic
        self._last_gui_update = 0.0
        self._gui_update_interval = 0.1  # 10Hz for GUI updates
        
        self._folder = self._server.gui.add_folder(name)
        
        with self._folder:
            self._enable_cb = self._server.gui.add_checkbox("Enable Twist Pub", False)
            self._frame_dropdown = self._server.gui.add_dropdown("Controlled Frame", options=["world"], initial_value="world")
            self._topic_dropdown = self._server.gui.add_dropdown("Twist Topic", options=["Unknown"], initial_value="Unknown")
            self._gain_slider = self._server.gui.add_slider("Gain", min=0.01, max=2.0, step=0.01, initial_value=1.0)
            self._linear_display = self._server.gui.add_vector3("Linear Cmd", initial_value=(0.0, 0.0, 0.0), disabled=True, step=0.001)
            self._angular_display = self._server.gui.add_vector3("Angular Cmd", initial_value=(0.0, 0.0, 0.0), disabled=True, step=0.001)
            
            @self._enable_cb.on_update
            def _(event):
                if self._enable_callback:
                    self._enable_callback(event.target.value, self._topic_dropdown.value)
                self._update_twist()

            @self._frame_dropdown.on_update
            def _(event):
                if event.target.value != self._targe_frame:
                    self._targe_frame = event.target.value
                    self._frame_changed = True

        self._line_handle = None
        self._controlled_frame_pose = None # np array [x,y,z,qx,qy,qz,qw]
        self._handle_pose = None # np array [x,y,z,qx,qy,qz,qw]

    def update_options(self, frames: List[str], topics: List[str]):
        if frames and self._frame_dropdown.options != frames:
            current = self._frame_dropdown.value
            self._frame_dropdown.options = frames
            if current in frames:
                self._frame_dropdown.value = current
            
        if topics and self._topic_dropdown.options != topics:
            current = self._topic_dropdown.value
            self._topic_dropdown.options = topics
            if current in topics:
                self._topic_dropdown.value = current

    def get_selected_frame(self) -> str:
        return self._frame_dropdown.value

    def set_controlled_frame_pose(self, pose: np.ndarray):
        """Called by main node with the current pose of the selected frame."""
        self._controlled_frame_pose = pose
        
        if self._frame_changed:
            try:
                # Teleport handle to this pose
                # pose is [x,y,z,qx,qy,qz,qw]
                position = pose[:3]
                # Viser wants w,x,y,z
                wxyz = np.array([pose[6], pose[3], pose[4], pose[5]])
                
                for name in self.handles:
                    self.update_pose(name, position, wxyz)
                self._frame_changed = False
            finally:
                # Ensure we stop tracking even if update fails
                self._frame_changed = False

        self._update_twist()

    def create_handle(
        self, name: str, position: list, wxyz: list, callback: Callable[[list, list], None]
    ):
        """Create a 6D transform control handle."""

        # Create transform control
        control = self._server.scene.add_transform_controls(
            f"/ik_controls/{name}", 
            position=np.array(position), 
            wxyz=np.array(wxyz), 
            scale=0.2
        )

        # Store handle
        self.handles[name] = control
        
        # Initialize handle pose [x,y,z,qx,qy,qz,qw]
        self._handle_pose = np.array([position[0], position[1], position[2], wxyz[1], wxyz[2], wxyz[3], wxyz[0]])

        # Setup callback
        @control.on_update
        def _(event):
            # Extract new pose
            pos = control.position
            rot = control.wxyz # w,x,y,z
            
            # Update internal handle pose
            self._handle_pose = np.array([pos[0], pos[1], pos[2], rot[1], rot[2], rot[3], rot[0]])
            
            callback(pos, rot)
            self._update_twist()

    def update_pose(self, name: str, position: list, wxyz: list):
        """Update handle pose externally (e.g. from robot state)."""
        if name in self.handles:
            control = self.handles[name]
            control.position = np.array(position)
            control.wxyz = np.array(wxyz)
            # Update internal handle pose
            self._handle_pose = np.array([position[0], position[1], position[2], wxyz[1], wxyz[2], wxyz[3], wxyz[0]])
            self._update_twist()

    def _update_twist(self):
        if not self._enable_cb.value:
            if self._line_handle:
                self._line_handle.remove()
                self._line_handle = None
            return

        if self._controlled_frame_pose is None or self._handle_pose is None:
            return

        # Compute Twist first (always needed for publishing)
        twist_np = twist_from_pose_np_diff(self._controlled_frame_pose, self._handle_pose)
        
        # Apply gain
        gain = self._gain_slider.value
        twist_np = twist_np * gain

        # Throttle GUI/scene updates to reduce WebSocket traffic
        current_time = time.time()
        should_update_gui = (current_time - self._last_gui_update) >= self._gui_update_interval
        
        if should_update_gui:
            self._last_gui_update = current_time
            
            if self._line_handle is None:
                self._line_handle = self._server.scene.add_line_segments(f"/ik_controls/{self.name}/line", points=np.zeros((1, 2, 3)), colors=np.array([1.0, 0.0, 0.0]))

            # Draw line
            start = self._controlled_frame_pose[:3]
            end = self._handle_pose[:3]
            self._line_handle.points = np.hstack((start, end)).reshape(1, 2, 3)

            # Update displays
            self._linear_display.value = (twist_np[0], twist_np[1], twist_np[2])
            self._angular_display.value = (twist_np[3], twist_np[4], twist_np[5])

        # Always publish twist at full rate
        msg = TwistStamped()
        msg.header.frame_id = "world" 
        
        msg.twist.linear.x = twist_np[0]
        msg.twist.linear.y = twist_np[1]
        msg.twist.linear.z = twist_np[2]
        msg.twist.angular.x = twist_np[3]
        msg.twist.angular.y = twist_np[4]
        msg.twist.angular.z = twist_np[5]
        
        if self._topic_dropdown.value != "Unknown":
            self._publish_callback(self._topic_dropdown.value, msg)
