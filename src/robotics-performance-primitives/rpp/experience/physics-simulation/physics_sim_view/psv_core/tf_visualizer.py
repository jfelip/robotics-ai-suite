# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import rclpy
import rclpy.duration
import viser
import numpy as np
import yaml
from geometry_msgs.msg import TransformStamped
from typing import Set, Dict, Optional, List
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from scipy.spatial.transform import Rotation

class TFVisualizer:
    def __init__(self, node: Node, server: viser.ViserServer, parent_folder: Optional[viser.GuiFolderHandle] = None, root_frame: str = "world"):
        self._node = node
        self._server = server
        self._root_frame = root_frame
        
        self._known_frames: Set[str] = set()
        self._frame_handles: Dict[str, viser.SceneNodeHandle] = {}
        self._text_handles: Dict[str, viser.SceneNodeHandle] = {}
        
        self._enabled = False
        self._show_names = False
        self._axis_scale = 0.2
        
        # Create folder for TF settings
        if parent_folder:
            with parent_folder:
                self._folder = self._server.gui.add_folder("TF Visualization")
        else:
            self._folder = self._server.gui.add_folder("TF Visualization")

        with self._folder:
            self._enable_cb = self._server.gui.add_checkbox("Show TF", False)
            self._names_cb = self._server.gui.add_checkbox("Show Names", False)
            self._scale_slider = self._server.gui.add_slider("Axis Scale", 0.01, 1.0, 0.05, 0.1)
            
            @self._enable_cb.on_update
            def _(event):
                self._enabled = event.target.value
                if not self._enabled:
                    # Remove all frames when disabled
                    for handle in self._frame_handles.values():
                        handle.remove()
                    self._frame_handles.clear()
                    for handle in self._text_handles.values():
                        handle.remove()
                    self._text_handles.clear()
                else:
                    # Trigger update to recreate them
                    self.update()
                
            @self._names_cb.on_update
            def _(event):
                self._show_names = event.target.value
                if self._enabled:
                    self.update()
                
            @self._scale_slider.on_update
            def _(event):
                self._axis_scale = event.target.value
                # Remove all frames to force recreation with new scale
                for handle in self._frame_handles.values():
                    handle.remove()
                self._frame_handles.clear()
                # Trigger update to recreate them immediately if enabled
                if self._enabled:
                    self.update()

        # Cache for transforms to avoid repeated lookups
        self._transform_cache = {}  # frame -> (position, wxyz, timestamp)
        self._cache_max_age = 0.1  # 100ms max age for cached transforms
        
        # Pre-allocated numpy buffers to avoid per-frame allocation churn
        self._pos_buf = {}   # frame -> pre-allocated np.array(3)
        self._wxyz_buf = {}  # frame -> pre-allocated np.array(4)
        
        # Discovery Timer (1Hz)
        self._node.create_timer(1.0, self._discovery_callback)
        
        # Cache update timer (30Hz) — sufficient for IK (30Hz) and visualization (60Hz)
        # which both tolerate a 33ms-old transform. Reduces CPU and np.array churn.
        self._node.create_timer(1.0/30.0, self._update_transform_cache)
        
        # Visualization update timer (60Hz for smooth TF frame rendering)
        self._node.create_timer(1.0/60.0, self._update_visualization)

    def _discovery_callback(self):
        # Always discover frames, even if visualization is disabled
        if not hasattr(self._node, "_tf_buffer"):
            return
            
        try:
            # Use tf2_ros buffer to discover frames instead of subscribing directly
            yaml_data = self._node._tf_buffer.all_frames_as_yaml()
            if not yaml_data:
                return
                
            data = yaml.safe_load(yaml_data)
            if data:
                current_frames = set(data.keys())
                
                # Prune frames that are no longer reported by the TF buffer
                stale = self._known_frames - current_frames
                for frame in stale:
                    self._known_frames.discard(frame)
                    self._transform_cache.pop(frame, None)
                    self._pos_buf.pop(frame, None)
                    self._wxyz_buf.pop(frame, None)
                    if frame in self._frame_handles:
                        self._frame_handles[frame].remove()
                        del self._frame_handles[frame]
                    if frame in self._text_handles:
                        self._text_handles[frame].remove()
                        del self._text_handles[frame]
                
                # Add newly discovered frames
                for frame in current_frames:
                    self._known_frames.add(frame)
        except Exception:
            pass

    def update(self):
        """Legacy method - calls both cache update and visualization update."""
        self._update_transform_cache()
        self._update_visualization()

    def _update_visualization(self):
        """Update the visual representation of TF frames (10Hz)."""
        if not self._enabled:
            return

        # We need access to the TF buffer to lookup transforms
        # Assuming the node has a _tf_buffer attribute as seen in VisualizerNode
        if not hasattr(self._node, "_tf_buffer"):
            return
        
        for frame, (position, wxyz) in self._transform_cache.items():
            if frame == self._root_frame:
                continue
            
            try:
                if frame not in self._frame_handles:
                    # Create frame
                    self._frame_handles[frame] = self._server.scene.add_frame(
                        f"/tf/{frame}",
                        position=position,
                        wxyz=wxyz,
                        axes_length=self._axis_scale,
                        axes_radius=self._axis_scale * 0.05,
                    )
                else:
                    # Update frame
                    handle = self._frame_handles[frame]
                    handle.position = position
                    handle.wxyz = wxyz
                
                # Handle Names
                if self._show_names:
                    if frame not in self._text_handles:
                        self._text_handles[frame] = self._server.scene.add_label(
                            f"/tf/{frame}/label",
                            text=frame,
                            position=position,
                        )
                    else:
                        self._text_handles[frame].position = position
                elif frame in self._text_handles:
                    self._text_handles[frame].remove()
                    del self._text_handles[frame]
                    
            except Exception:
                pass

    def _update_transform_cache(self):
        """Update the transform cache for all known frames."""
        if not hasattr(self._node, "_tf_buffer"):
            return
            
        buffer = self._node._tf_buffer
        
        for frame in self._known_frames:
            if frame == self._root_frame:
                continue
                
            try:
                # Use timeout=Duration(0) to make it non-blocking
                if buffer.can_transform(self._root_frame, frame, rclpy.time.Time(), timeout=rclpy.duration.Duration(seconds=0)):
                    trans = buffer.lookup_transform(self._root_frame, frame, rclpy.time.Time())
                    
                    t = trans.transform.translation
                    r = trans.transform.rotation
                    
                    # Re-use pre-allocated buffers to avoid GC churn
                    if frame not in self._pos_buf:
                        self._pos_buf[frame] = np.empty(3)
                        self._wxyz_buf[frame] = np.empty(4)
                    self._pos_buf[frame][:] = [t.x, t.y, t.z]
                    self._wxyz_buf[frame][:] = [r.w, r.x, r.y, r.z]
                    
                    self._transform_cache[frame] = (self._pos_buf[frame], self._wxyz_buf[frame])
            except Exception:
                pass
    
    def get_cached_transform(self, frame: str):
        """Get a cached transform. Returns (position, wxyz) or None if not available."""
        return self._transform_cache.get(frame)

    def get_known_frames(self) -> List[str]:
        return sorted(list(self._known_frames))
