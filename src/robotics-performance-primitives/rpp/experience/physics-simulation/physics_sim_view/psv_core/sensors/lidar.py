# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import viser
import numpy as np
from typing import Any

class LidarVisualizer:
    def __init__(self, server: viser.ViserServer):
        self._server = server
        self._handles = {}

    def update(self, name: str, msg: Any, transform: np.ndarray):
        """Update lidar point cloud."""
        points_world = None
        colors = None
        
        if hasattr(msg, "ranges"):  # LaserScan
            points_world = self._process_laser_scan(msg, transform)
        elif hasattr(msg, "data") and hasattr(msg, "fields"):  # PointCloud2
            points_world, colors = self._process_point_cloud2(msg, transform)
            
        if points_world is not None and len(points_world) > 0:
            if colors is None:
                colors = np.tile(np.array([[0, 255, 0]], dtype=np.uint8), (len(points_world), 1))
            if name in self._handles:
                # Update existing point cloud (avoids recreating the viser scene node)
                self._handles[name].points = points_world
                self._handles[name].colors = colors
            else:
                self._handles[name] = self._server.scene.add_point_cloud(
                    f"/sensors/lidar/{name}",
                    points=points_world,
                    colors=colors,
                    point_size=0.05,
                )

    def remove(self, name: str):
        if name in self._handles:
            self._handles[name].remove()
            del self._handles[name]

    def _process_laser_scan(self, msg, transform):
        # Convert LaserScan to PointCloud
        angles = np.arange(
            msg.angle_min,
            msg.angle_min + msg.angle_increment * len(msg.ranges),
            msg.angle_increment,
        )

        # Filter invalid ranges
        ranges = np.array(msg.ranges)
        valid = (ranges >= msg.range_min) & (ranges <= msg.range_max)

        if not np.any(valid):
            return None

        r = ranges[valid]
        theta = angles[: len(ranges)][valid]

        # Polar to Cartesian (in sensor frame)
        x = r * np.cos(theta)
        y = r * np.sin(theta)
        z = np.zeros_like(x)

        points = np.stack([x, y, z], axis=1)

        # Transform to world frame
        # P_world = T * P_sensor
        # Homogeneous coordinates
        points_h = np.hstack([points, np.ones((len(points), 1))])
        points_world = (transform @ points_h.T).T[:, :3]
        return points_world

    def _process_point_cloud2(self, msg, transform):
        # Basic PointCloud2 parser
        # We assume fields x, y, z are present and float32
        
        # Find offsets
        x_offset = -1
        y_offset = -1
        z_offset = -1
        rgb_offset = -1
        rgb_datatype = None
        point_step = msg.point_step
        
        for field in msg.fields:
            if field.name == 'x': x_offset = field.offset
            elif field.name == 'y': y_offset = field.offset
            elif field.name == 'z': z_offset = field.offset
            elif field.name in ('rgb', 'rgba'):
                rgb_offset = field.offset
                rgb_datatype = field.datatype
            
        if x_offset == -1 or y_offset == -1 or z_offset == -1:
            return None, None

        # Extract data
        # This is a simplified parser, assuming little endian and float32
        # For production, use sensor_msgs_py.point_cloud2.read_points
        
        data = np.frombuffer(msg.data, dtype=np.uint8)
        
        # Reshape to (N, point_step)
        n_points = msg.width * msg.height
        if len(data) != n_points * point_step:
            return None, None
            
        data = data.reshape(n_points, point_step)
        
        # Extract x, y, z
        # Assuming float32 (4 bytes)
        x_bytes = data[:, x_offset:x_offset+4]
        y_bytes = data[:, y_offset:y_offset+4]
        z_bytes = data[:, z_offset:z_offset+4]
        
        x = x_bytes.view(dtype=np.float32).flatten()
        y = y_bytes.view(dtype=np.float32).flatten()
        z = z_bytes.view(dtype=np.float32).flatten()
        
        points = np.stack([x, y, z], axis=1)
        
        # Filter NaNs
        valid = ~np.isnan(points).any(axis=1)
        points = points[valid]
        
        if len(points) == 0:
            return None, None

        colors = None
        if rgb_offset >= 0:
            rgb_bytes = data[:, rgb_offset:rgb_offset+4]
            if rgb_datatype == 6:  # UINT32
                packed = rgb_bytes.view(dtype=np.uint32).flatten()
            else:
                packed = rgb_bytes.copy().view(dtype=np.float32).view(dtype=np.uint32).flatten()
            packed = packed[valid]
            colors = np.stack([
                packed & 0xFF,
                (packed >> 8) & 0xFF,
                (packed >> 16) & 0xFF,
            ], axis=1).astype(np.uint8)
            
        # Transform to world frame
        points_h = np.hstack([points, np.ones((len(points), 1))])
        points_world = (transform @ points_h.T).T[:, :3]
        return points_world, colors
