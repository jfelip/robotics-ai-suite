# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import viser
import numpy as np
import time
from datetime import datetime
from typing import Any, Optional, Dict, Callable


class CameraVisualizer:
    def __init__(self, server: viser.ViserServer, parent_folder=None, 
                 on_toggle_callback: Optional[Callable[[str, bool], None]] = None):
        """Initialize the camera visualizer.
        
        Args:
            server: Viser server instance
            parent_folder: Optional parent GUI folder to add cameras under
            on_toggle_callback: Optional callback when camera is toggled (name, enabled)
        """
        self._server = server
        self._parent_folder = parent_folder
        self._on_toggle_callback = on_toggle_callback
        self._gui_elements: Dict[str, Dict[str, Any]] = {}
        self._frustum_handles: Dict[str, viser.SceneNodeHandle] = {}
        self._camera_enabled: Dict[str, bool] = {}

        # --- Throttling state ---
        # GUI image update interval (seconds).  The browser cannot
        # usefully display much faster than ~10 Hz; higher rates just
        # burn CPU on JPEG encoding + WebSocket sends and block the
        # single-threaded ROS executor.
        self._gui_image_interval: float = 0.1   # 10 Hz
        self._last_gui_image_time: Dict[str, float] = {}  # cam → monotonic time

        # Frustum geometry only needs updating when the camera moves.
        self._last_frustum_transform: Dict[str, np.ndarray] = {}  # cam → 4×4
        self._last_frustum_slider: Dict[str, float] = {}  # cam → slider value

        # Status text update interval
        self._status_interval: float = 0.5  # 2 Hz — timestamp text doesn't need 20 Hz
        self._last_status_time: Dict[str, float] = {}

    def _build_compact_header(self, name: str, info_msg: Optional[Any] = None) -> str:
        """Build compact camera header: name (WxH | frame_id | cx:X cy:Y fx:F fy:F)"""
        if info_msg:
            K = np.array(info_msg.k).reshape(3, 3)
            fx = K[0, 0]
            fy = K[1, 1]
            cx = K[0, 2]
            cy = K[1, 2]
            width = info_msg.width
            height = info_msg.height
            frame_id = info_msg.header.frame_id if hasattr(info_msg, 'header') else '?'
            return f"{name} ({width}x{height} | {frame_id} | cx:{cx:.0f} cy:{cy:.0f} fx:{fx:.0f} fy:{fy:.0f})"
        return name

    def ensure_gui(self, name: str, info_msg: Optional[Any] = None, 
                   near: float = 0.01, far: float = 100.0):
        """Ensure GUI elements exist for a camera. Call this before update().
        
        Args:
            name: Camera name/topic
            info_msg: Optional CameraInfo message
            near: Near clipping plane distance (meters)
            far: Far clipping plane distance (meters)
        """
        if name in self._gui_elements:
            # Update near/far if provided and different
            if self._gui_elements[name]['near'] != near:
                self._gui_elements[name]['near'] = near
                # Update the display text
                try:
                    self._gui_elements[name]['near_text'].value = f"{near:.3f} m"
                except Exception:
                    pass
            self._gui_elements[name]['far'] = far
            return
        
        self._camera_enabled[name] = True
        header = self._build_compact_header(name, info_msg)
        
        # Create folder for this camera
        # If parent_folder is set, use context manager to nest the folder
        if self._parent_folder:
            with self._parent_folder:
                folder = self._server.gui.add_folder(header)
        else:
            folder = self._server.gui.add_folder(header)
        
        with folder:
            # Checkbox to enable/disable camera visualization
            checkbox = self._server.gui.add_checkbox(
                label="Show camera feed", 
                initial_value=True
            )
            
            # Checkbox to enable/disable frustum visualization
            frustum_checkbox = self._server.gui.add_checkbox(
                label="Show frustum",
                initial_value=True
            )
            
            # Status text (plain text, no markdown)
            status_text = self._server.gui.add_text(
                label="Status",
                initial_value="Waiting for data...",
                disabled=True
            )
            
            # Near plane info (read-only, from config)
            near_text = self._server.gui.add_text(
                label="Near Plane",
                initial_value=f"{near:.3f} m",
                disabled=True
            )
            
            # Far plane slider for visualization (adjustable for viewing convenience)
            far_slider = self._server.gui.add_slider(
                "Frustum Depth", min=0.1, max=2.0, step=0.01, initial_value=0.3
            )
            
            # Image placeholder (will be created on first image)
            image_handle = None

        # Store elements
        self._gui_elements[name] = {
            'folder': folder,
            'checkbox': checkbox,
            'frustum_checkbox': frustum_checkbox,
            'status': status_text,
            'near_text': near_text,
            'far_slider': far_slider,
            'image': image_handle,
            'last_update': time.time(),
            'info_msg': info_msg,
            'near': near,
            'far': far,
        }
        
        # Set up checkbox callback
        @checkbox.on_update
        def _(event, cam_name=name):
            enabled = event.target.value
            self._camera_enabled[cam_name] = enabled

            if not enabled:
                # Remove image and frustum when disabled
                self._clear_camera_content(cam_name)

            # Notify external callback (for subscribe/unsubscribe)
            if self._on_toggle_callback:
                self._on_toggle_callback(cam_name, enabled)
        
        # Set up frustum checkbox callback
        @frustum_checkbox.on_update
        def _(event, cam_name=name):
            if not event.target.value:
                # Remove frustum when disabled
                self._clear_frustum(cam_name)

    def _clear_camera_content(self, name: str):
        """Clear image and frustum for a camera (when disabled)."""
        if name in self._gui_elements:
            elements = self._gui_elements[name]
            # Remove image widget
            if elements['image'] is not None:
                try:
                    elements['image'].remove()
                except Exception:
                    pass
                elements['image'] = None

        # Remove frustum from scene
        self._clear_frustum(name)
    
    def _clear_frustum(self, name: str):
        """Clear only the frustum for a camera."""
        if name in self._frustum_handles:
            try:
                self._frustum_handles[name].remove()
            except Exception:
                pass
            del self._frustum_handles[name]    
    
    def is_enabled(self, name: str) -> bool:
        """Check if camera visualization is enabled."""
        return self._camera_enabled.get(name, True)

    def update(self, name: str, image_msg: Any, info_msg: Optional[Any], 
               transform: Optional[np.ndarray], frame_id: str, tf_error: Optional[str] = None,
               near: float = 0.01, far: float = 100.0):
        """Update camera visualization (Image widget + Frustum).
        
        Args:
            name: Camera topic name
            image_msg: ROS Image message
            info_msg: ROS CameraInfo message (optional)
            transform: 4x4 transform matrix (None if TF not available)
            frame_id: Frame ID from the image header
            tf_error: Error message if TF lookup failed
            near: Near clipping plane distance (meters)
            far: Far clipping plane distance (meters)
        """
        # Ensure GUI exists
        self.ensure_gui(name, info_msg, near, far)
        
        # Skip if disabled
        if not self._camera_enabled.get(name, True):
            return
        
        # Update stored info_msg
        if info_msg:
            self._gui_elements[name]['info_msg'] = info_msg
            # Update folder title with camera info
            header = self._build_compact_header(name, info_msg)
            try:
                self._gui_elements[name]['folder'].name = header
            except Exception:
                pass
        
        now = time.monotonic()

        # 1. Update status info (throttled — 2 Hz is plenty for timestamp text)
        if now - self._last_status_time.get(name, 0.0) >= self._status_interval:
            self._update_status(name, image_msg, frame_id, tf_error)
            self._last_status_time[name] = now

        # 2. Update GUI Image (throttled — browser can't display >10 Hz usefully
        #    and JPEG encoding + WebSocket send blocks the ROS executor thread)
        if image_msg:
            if now - self._last_gui_image_time.get(name, 0.0) >= self._gui_image_interval:
                self._update_gui_image(name, image_msg)
                self._last_gui_image_time[name] = now

        # 3. Update Frustum only when transform or slider actually changed
        if info_msg and transform is not None:
            prev_T = self._last_frustum_transform.get(name)
            slider_val = self._gui_elements[name]['far_slider'].value
            prev_slider = self._last_frustum_slider.get(name)
            transform_changed = prev_T is None or not np.allclose(prev_T, transform, atol=1e-6)
            slider_changed = prev_slider is None or abs(slider_val - prev_slider) > 1e-4
            if transform_changed or slider_changed:
                self._update_frustum(name, info_msg, transform)
                self._last_frustum_transform[name] = transform.copy()
                self._last_frustum_slider[name] = slider_val

    def _update_status(self, name: str, image_msg: Any, frame_id: str, tf_error: Optional[str]):
        """Update the status text with timestamp and TF info (plain text)."""
        elements = self._gui_elements[name]
        elements['last_update'] = time.time()
        
        # Format timestamp from message header
        if hasattr(image_msg, 'header') and hasattr(image_msg.header, 'stamp'):
            stamp = image_msg.header.stamp
            timestamp_sec = stamp.sec + stamp.nanosec * 1e-9
            dt = datetime.fromtimestamp(timestamp_sec)
            timestamp_str = dt.strftime("%H:%M:%S.") + f"{stamp.nanosec // 1000000:03d}"
        else:
            timestamp_str = "N/A"
        
        # Build plain text status
        encoding = image_msg.encoding if hasattr(image_msg, 'encoding') else 'N/A'
        size = f"{image_msg.width}x{image_msg.height}"
        
        if tf_error:
            tf_status = f"TF ERROR: {tf_error}"
        else:
            tf_status = "TF OK"
        
        # Check if we have info_msg stored
        has_info = 'info_msg' in elements and elements['info_msg'] is not None
        info_status = "Info OK" if has_info else "No CameraInfo"
        
        status_text = f"{timestamp_str} | {frame_id} | {size} | {encoding} | {tf_status} | {info_status}"
        elements['status'].value = status_text

    def _update_gui_image(self, name: str, msg: Any):
        image = self._decode_image(msg)
        if image is None:
            return

        elements = self._gui_elements[name]
        try:
            if elements['image'] is None:
                with elements['folder']:
                    elements['image'] = self._server.gui.add_image(
                        image, label="Image", format="jpeg"
                    )
            else:
                elements['image'].image = image
        except Exception as e:
            print(f"Error updating GUI image for {name}: {e}")

    def _decode_image(self, msg: Any) -> Optional[np.ndarray]:
        if not hasattr(msg, "data") or not msg.data:
            return None

        try:
            image = None
            if image is None:
                # Manual decoding fallback
                width = msg.width
                height = msg.height
                encoding = msg.encoding.lower()
                
                if encoding == "rgb8":
                    image = np.frombuffer(msg.data, dtype=np.uint8).reshape(height, width, 3)
                elif encoding == "bgr8":
                    image = np.frombuffer(msg.data, dtype=np.uint8).reshape(height, width, 3)
                    image = image[..., ::-1].copy()  # BGR to RGB, copy to ensure contiguous
                elif encoding == "mono8":
                    gray = np.frombuffer(msg.data, dtype=np.uint8).reshape(height, width)
                    image = np.stack([gray, gray, gray], axis=-1)
                elif encoding == "rgba8":
                    image = np.frombuffer(msg.data, dtype=np.uint8).reshape(height, width, 4)
                    image = image[:, :, :3].copy()  # Drop alpha channel
                elif encoding == "bgra8":
                    image = np.frombuffer(msg.data, dtype=np.uint8).reshape(height, width, 4)
                    image = image[:, :, :3][..., ::-1].copy()  # Drop alpha, BGR to RGB
                elif encoding in ("16uc1", "mono16"):
                    # Depth image - normalize to 8-bit for display
                    depth = np.frombuffer(msg.data, dtype=np.uint16).reshape(height, width)
                    # Normalize to 0-255 range
                    depth_norm = (depth.astype(np.float32) / depth.max() * 255).astype(np.uint8)
                    image = np.stack([depth_norm, depth_norm, depth_norm], axis=-1)
                elif encoding == "32fc1":
                    # Float depth image - normalize to 8-bit for display
                    depth = np.frombuffer(msg.data, dtype=np.float32).reshape(height, width)
                    # Handle NaN/Inf
                    depth = np.nan_to_num(depth, nan=0.0, posinf=0.0, neginf=0.0)
                    if depth.max() > 0:
                        depth_norm = (depth / depth.max() * 255).astype(np.uint8)
                    else:
                        depth_norm = np.zeros((height, width), dtype=np.uint8)
                    image = np.stack([depth_norm, depth_norm, depth_norm], axis=-1)
                else:
                    print(f"Unsupported image encoding: {msg.encoding}")
                    return None
                    
            # Ensure image is contiguous and correct dtype
            if image is not None:
                if not image.flags['C_CONTIGUOUS']:
                    image = np.ascontiguousarray(image, dtype=np.uint8)
                elif image.dtype != np.uint8:
                    image = image.astype(np.uint8)
                
            return image
        except Exception as e:
            print(f"Error decoding image: {e}")
            import traceback
            traceback.print_exc()
            return None

    def _update_frustum(self, name: str, info: Any, transform: np.ndarray):
        """Update frustum visualization."""
        elements = self._gui_elements[name]
        
        # Check if frustum visualization is enabled
        if not elements['frustum_checkbox'].value:
            self._clear_frustum(name)
            return

        # Extract intrinsics
        K = np.array(info.k).reshape(3, 3)
        fx = K[0, 0]
        fy = K[1, 1]
        cx = K[0, 2]
        cy = K[1, 2]
        width = info.width
        height = info.height

        # Get near from config (fixed), far from slider (adjustable for visualization)
        Z_near = elements.get('near', 0.01)
        Z_far = elements['far_slider'].value
        
        # Compute corners at near and far depths
        corners_uv = [
            (0, 0),
            (width, 0),
            (width, height),
            (0, height)
        ]
        
        # Far plane corners
        points_far = []
        for u, v in corners_uv:
            x = (u - cx) * Z_far / fx
            y = (v - cy) * Z_far / fy
            points_far.append([x, y, Z_far])
        points_far = np.array(points_far)
        
        # Near plane corners
        points_near = []
        for u, v in corners_uv:
            x = (u - cx) * Z_near / fx
            y = (v - cy) * Z_near / fy
            points_near.append([x, y, Z_near])
        points_near = np.array(points_near)
        
        origin = np.array([0.0, 0.0, 0.0])
        
        lines_points = []
        lines_colors = []
        
        # Colors
        yellow = [1.0, 1.0, 0.0]  # Yellow for main frustum
        cyan = [0.0, 1.0, 1.0]    # Cyan for near plane
        
        # Lines: Origin -> Far Corners (main frustum edges)
        for p in points_far:
            lines_points.append([origin, p])
            lines_colors.append([yellow, yellow])
            
        # Lines: Far plane rectangle
        for i in range(4):
            p1 = points_far[i]
            p2 = points_far[(i + 1) % 4]
            lines_points.append([p1, p2])
            lines_colors.append([yellow, yellow])
        
        # Lines: Near plane rectangle (only if near > epsilon)
        if Z_near > 0.001:
            for i in range(4):
                p1 = points_near[i]
                p2 = points_near[(i + 1) % 4]
                lines_points.append([p1, p2])
                lines_colors.append([cyan, cyan])
            
            # Connect near plane corners to far plane corners (shows depth range)
            for i in range(4):
                lines_points.append([points_near[i], points_far[i]])
                lines_colors.append([cyan, yellow])  # Gradient from near to far
        
        # Add up-indicator triangle at the top of the frustum (far plane)
        top_left = points_far[0]
        top_right = points_far[1]
        top_center = (top_left + top_right) / 2
        
        # Calculate triangle size (proportional to top edge width)
        top_width = np.linalg.norm(top_right - top_left)
        triangle_size = top_width * 0.15  # 15% of top edge width
        
        # Triangle apex points "up" in camera frame (negative Y in optical frame)
        triangle_apex = top_center.copy()
        triangle_apex[1] -= triangle_size  # Move up (negative Y)
        
        triangle_left = top_center - (top_right - top_left) * 0.1
        triangle_right = top_center + (top_right - top_left) * 0.1
        
        # Add triangle lines
        up_color = [0.0, 1.0, 0.0]  # Green for up indicator
        lines_points.append([triangle_left, triangle_apex])
        lines_colors.append([up_color, up_color])
        lines_points.append([triangle_right, triangle_apex])
        lines_colors.append([up_color, up_color])
        lines_points.append([triangle_left, triangle_right])
        lines_colors.append([up_color, up_color])
            
        # Add/Update Line Segments
        pos = transform[:3, 3]
        from scipy.spatial.transform import Rotation
        wxyz = Rotation.from_matrix(transform[:3, :3]).as_quat()[[3, 0, 1, 2]]
        
        # Sanitize name for scene path (replace slashes)
        safe_name = name.replace('/', '_').lstrip('_')
        
        if name in self._frustum_handles:
            # Update existing handle (avoids recreating the viser scene node)
            handle = self._frustum_handles[name]
            handle.points = np.array(lines_points, dtype=np.float32)
            handle.colors = np.array(lines_colors, dtype=np.float32)
            handle.position = pos
            handle.wxyz = wxyz
        else:
            self._frustum_handles[name] = self._server.scene.add_line_segments(
                f"/sensors/camera/{safe_name}/frustum",
                points=np.array(lines_points, dtype=np.float32),
                colors=np.array(lines_colors, dtype=np.float32),
                position=pos,
                wxyz=wxyz,
                line_width=2.0
            )

    def remove(self, name: str):
        """Remove camera visualization completely."""
        self._clear_camera_content(name)
        if name in self._gui_elements:
            try:
                self._gui_elements[name]['folder'].remove()
            except Exception:
                pass
            del self._gui_elements[name]
        if name in self._camera_enabled:
            del self._camera_enabled[name]

    def _rot_matrix_to_wxyz(self, R):
        from scipy.spatial.transform import Rotation
        return Rotation.from_matrix(R).as_quat()[[3, 0, 1, 2]]
