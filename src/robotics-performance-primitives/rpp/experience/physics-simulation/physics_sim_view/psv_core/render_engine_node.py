# Copyright (c) 2025 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""
ROS2 node wrapper for the render engine.

This node subscribes to SimulationState messages and updates the render engine
scene accordingly. It can publish camera images and supports multiple backends.

Usage:
    ros2 run physics_sim_view render_engine_node --ros-args \\
        -p backend:=pyrender \\
        -p config_file:=/path/to/scene.yaml
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
import numpy as np
import os
import re
import time
import gc
import resource
import ctypes
import tracemalloc
from collections import deque
from dataclasses import dataclass, field
from typing import Dict, Optional, List, Any, Tuple

# ---------------------------------------------------------------------------
# glibc malloc tuning (same as render_engine_pyrender.py — whichever is
# imported first will set it; mallopt is idempotent for these params).
# ---------------------------------------------------------------------------
try:
    _libc_init = ctypes.CDLL('libc.so.6')
    _libc_init.mallopt(-3, 65536)   # M_MMAP_THRESHOLD: 64 KB
    _libc_init.mallopt(-1, 65536)   # M_TRIM_THRESHOLD: 64 KB
    _libc_init.mallopt(-4, 65536)   # M_MMAP_MAX: many mmap regions
    del _libc_init
except Exception:
    pass

from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import Header
from geometry_msgs.msg import TransformStamped

try:
    from tf2_ros import Buffer, TransformListener, TransformException
    HAS_TF2 = True
except ImportError:
    HAS_TF2 = False

from physics_sim_interfaces.msg import SimulationState

from psv_core.camera_mounts import CameraMounts
from psv_core.image_sinks import ImageSink, create_image_sink
from psv_core.supersample import Supersampler
from psv_core.publish_schedule import PublishSchedule
from psv_core.render_backends import (
    create_render_engine,
    get_available_backends,
    resolve_backend,
    GenericRenderEngine,
    CameraIntrinsics,
    LinkState,
    RenderMode,
)
from psv_core.render_backends.utils import ros_to_opengl_camera
from psv_core.scene_config import load_scene_config


# =============================================================================
# YAML Variable Substitution
# =============================================================================

def substitute_yaml_variables(config: dict) -> dict:
    """
    Recursively substitute ${variable_name} patterns in YAML config.
    
    Variables are resolved from the top-level keys in the config dictionary.
    For example, if config has 'robot_name: "ca01"', then '${robot_name}' 
    will be replaced with 'ca01' throughout the config.
    
    Args:
        config: The parsed YAML configuration dictionary
        
    Returns:
        Config dictionary with all ${variable} patterns substituted
    """
    if not isinstance(config, dict):
        return config
    
    # Collect top-level variables (non-dict, non-list values)
    variables = {}
    for key, value in config.items():
        if isinstance(value, (str, int, float, bool)):
            variables[key] = str(value)
    
    def substitute_value(value):
        """Recursively substitute variables in a value."""
        if isinstance(value, str):
            # Replace ${var_name} patterns with their values
            def replace_var(match):
                var_name = match.group(1)
                return variables.get(var_name, match.group(0))
            return re.sub(r'\$\{(\w+)\}', replace_var, value)
        elif isinstance(value, dict):
            return {k: substitute_value(v) for k, v in value.items()}
        elif isinstance(value, list):
            return [substitute_value(item) for item in value]
        else:
            return value
    
    return substitute_value(config)


# =============================================================================
# Telemetry System
# =============================================================================

@dataclass
class TimingStats:
    """Statistics for a timing measurement."""
    samples: deque = field(default_factory=lambda: deque(maxlen=100))
    call_count: int = 0
    total_time_ms: float = 0.0
    
    def record(self, duration_ms: float):
        """Record a timing sample."""
        self.samples.append(duration_ms)
        self.call_count += 1
        self.total_time_ms += duration_ms
    
    def get_stats(self) -> tuple:
        """Return (mean_ms, std_ms, min_ms, max_ms, count)."""
        if not self.samples:
            return (0.0, 0.0, 0.0, 0.0, 0)
        
        samples = list(self.samples)
        mean_ms = np.mean(samples)
        std_ms = np.std(samples)
        min_ms = np.min(samples)
        max_ms = np.max(samples)
        
        return (mean_ms, std_ms, min_ms, max_ms, self.call_count)
    
    def reset(self):
        """Reset statistics."""
        self.samples.clear()
        self.call_count = 0
        self.total_time_ms = 0.0


class TelemetryManager:
    """Manages telemetry measurements for the render engine node."""
    
    def __init__(self, logger=None, render_engine=None, clock=None):
        # Logger for ROS log output
        self._logger = logger
        
        # Reference to render engine for GPU info and profiling
        self._render_engine = render_engine
        
        # ROS clock for simulation time (for Hz calculations)
        self._clock = clock
        
        # Main loop timing
        self.main_loop = TimingStats()
        
        # Scene parsing (from SimulationState callback)
        self.scene_parsing = TimingStats()
        self.add_objects = TimingStats()
        self.update_objects = TimingStats()
        
        # Render pipeline (per frame)
        self.render_total = TimingStats()
        self.render_camera = TimingStats()
        self.get_images = TimingStats()
        self.image_to_msg = TimingStats()
        self.publish = TimingStats()
        
        # ROS spin
        self.ros_spin = TimingStats()

        # Interactive viewer frame (input, overlays and window render)
        self.viewer_frame = TimingStats()
        
        # Per-camera stats
        self.per_camera_render: Dict[str, TimingStats] = {}
        self.per_camera_publish: Dict[str, TimingStats] = {}
        self.per_camera_info: Dict[str, str] = {}  # cam_name -> compact info string
        self.per_camera_frame_count: Dict[str, int] = {}  # cam_name -> frame count for Hz calc
        self.per_camera_target_rate: Dict[str, float] = {}  # cam_name -> target publish rate
        
        # Tracking - use ROS time for Hz calculations (simulation time)
        # Wall clock time is used as fallback and for should_print timing
        self._last_print_time_wall = time.time()
        self._last_print_time_ros: Optional[float] = None  # Set on first update
        self._frame_count = 0
        self._state_count = 0
        
        # ---- Memory telemetry ----
        self._rss_samples: deque = deque(maxlen=60)   # RSS in MB per telemetry tick
        self._rss_at_start_mb: float = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024.0
        self._rss_at_last_print_mb: float = self._rss_at_start_mb
        self._gc_freed_total: int = 0                 # objects freed by gc.collect()
        self._tracemalloc_started: bool = False
        # NOTE: tracemalloc is disabled by default — start(25) adds per-allocation
        # overhead, and take_snapshot()+compare_to() takes 1-2 seconds, which
        # blocks the telemetry timer callback and starves TF/SimState processing.
        # Enable only for debugging: set _enable_tracemalloc=True on the instance.
        self._enable_tracemalloc: bool = False
        self._tracemalloc_snapshot = None
    
    def set_clock(self, clock):
        """Set the ROS clock for simulation time calculations."""
        self._clock = clock
    
    def _get_ros_time_sec(self) -> Optional[float]:
        """Get current ROS time in seconds, or None if not available."""
        if self._clock is not None:
            try:
                return self._clock.now().nanoseconds / 1e9
            except Exception:
                pass
        return None
    
    def get_camera_stats(self, cam_name: str) -> tuple:
        """Get or create per-camera timing stats."""
        if cam_name not in self.per_camera_render:
            self.per_camera_render[cam_name] = TimingStats()
            self.per_camera_publish[cam_name] = TimingStats()
            self.per_camera_frame_count[cam_name] = 0
        return self.per_camera_render[cam_name], self.per_camera_publish[cam_name]
    
    def increment_camera_frame(self, cam_name: str):
        """Increment frame counter for a specific camera."""
        if cam_name not in self.per_camera_frame_count:
            self.per_camera_frame_count[cam_name] = 0
        self.per_camera_frame_count[cam_name] += 1
    
    def set_camera_info(self, cam_name: str, width: int, height: int, 
                        frame_id: str, cx: float, cy: float, fx: float, fy: float):
        """Store camera info for telemetry display."""
        self.per_camera_info[cam_name] = (
            f"{width}x{height} | {frame_id} | "
            f"cx:{cx:.0f} cy:{cy:.0f} fx:{fx:.0f} fy:{fy:.0f}"
        )
    
    def register_camera_config(self, cam_name: str, config: Dict[str, Any]):
        """Register camera configuration for telemetry display (dict version)."""
        self.set_camera_info(
            cam_name,
            width=config.get('width', 0),
            height=config.get('height', 0),
            frame_id=config.get('frame_id', '?'),
            cx=config.get('cx', 0),
            cy=config.get('cy', 0),
            fx=config.get('fx', 0),
            fy=config.get('fy', 0),
        )
        # Store target publish rate for Hz comparison
        self.per_camera_target_rate[cam_name] = config.get('publish_rate', 30.0)
    
    def set_render_engine(self, engine):
        """Set the render engine reference for GPU info and profiling."""
        self._render_engine = engine
    
    def increment_frame(self):
        """Increment frame counter."""
        self._frame_count += 1
    
    def increment_state(self):
        """Increment state update counter."""
        self._state_count += 1
    
    def should_print(self, interval: float = 1.0) -> bool:
        """Check if we should print telemetry (uses wall clock for consistent intervals)."""
        now = time.time()
        if now - self._last_print_time_wall >= interval:
            return True
        return False
    
    def print_and_reset(self):
        """Print telemetry report and reset counters."""
        now_wall = time.time()
        elapsed_wall = now_wall - self._last_print_time_wall
        
        # Calculate Hz using ROS time (simulation time) if available
        now_ros = self._get_ros_time_sec()
        if now_ros is not None and self._last_print_time_ros is not None:
            elapsed_ros = now_ros - self._last_print_time_ros
        else:
            elapsed_ros = elapsed_wall  # Fallback to wall time
        
        # Calculate FPS both ways
        sim_fps = self._frame_count / elapsed_ros if elapsed_ros > 0 else 0.0
        real_fps = self._frame_count / elapsed_wall if elapsed_wall > 0 else 0.0
        sim_state_hz = self._state_count / elapsed_ros if elapsed_ros > 0 else 0.0
        real_state_hz = self._state_count / elapsed_wall if elapsed_wall > 0 else 0.0
        
        # Build report
        WIDTH = 70
        lines = []
        lines.append("")
        lines.append("=" * WIDTH)
        lines.append("  RENDER ENGINE TELEMETRY")
        lines.append("=" * WIDTH)
        
        # GPU/Backend info (if available)
        if self._render_engine is not None and hasattr(self._render_engine, 'get_gpu_info'):
            try:
                gpu_info = self._render_engine.get_gpu_info()
                lines.append(f"  GPU: {gpu_info.get('renderer', 'Unknown')}")
                lines.append(f"  OpenGL: {gpu_info.get('version', 'Unknown')} | GLSL: {gpu_info.get('glsl_version', 'Unknown')}")
                lines.append(f"  Vendor: {gpu_info.get('vendor', 'Unknown')} | Backend: {gpu_info.get('backend', 'Unknown')}")
                lines.append("-" * WIDTH)
            except Exception:
                pass
        
        # Show both sim and real FPS
        lines.append(f"  Sim Time:      {elapsed_ros:5.2f}s  |  Wall Time:  {elapsed_wall:.2f}s  |  Ratio: {elapsed_ros/elapsed_wall:.2f}x" if elapsed_wall > 0 else "")
        lines.append(f"  Frames:        {self._frame_count:5d}   |  Sim FPS:   {sim_fps:5.1f}   |  Real FPS: {real_fps:.1f}")
        lines.append(f"  State Updates: {self._state_count:5d}   |  Sim Hz:    {sim_state_hz:5.1f}   |  Real Hz:  {real_state_hz:.1f}")
        lines.append("-" * WIDTH)
        
        # Helper to format stats
        def fmt_stats(name: str, stats: TimingStats, indent: int = 0) -> str:
            mean, std, min_v, max_v, count = stats.get_stats()
            prefix = "    " * indent + "|-- " if indent > 0 else ""
            if count == 0:
                return f"{prefix}{name}: (no data)"
            return f"{prefix}{name}: {mean:.2f}ms ±{std:.2f}  [min:{min_v:.2f} max:{max_v:.2f}] ({count} calls)"
        
        # Main loop
        lines.append(fmt_stats("Main Loop Total", self.main_loop))
        
        # Scene parsing section
        lines.append("")
        lines.append("  Scene Updates:")
        lines.append(fmt_stats("Scene Parsing", self.scene_parsing, 1))
        lines.append(fmt_stats("Add Objects", self.add_objects, 2))
        lines.append(fmt_stats("Update Objects", self.update_objects, 2))
        
        # Render pipeline section
        lines.append("")
        lines.append("  Render Pipeline:")
        lines.append(fmt_stats("Render Total", self.render_total, 1))
        lines.append(fmt_stats("Render Camera", self.render_camera, 2))
        lines.append(fmt_stats("Get Images", self.get_images, 2))
        lines.append(fmt_stats("Image to ROS Msg", self.image_to_msg, 2))
        lines.append(fmt_stats("Publish", self.publish, 2))
        
        # Per-camera stats (DEBUG level - less relevant with one camera per process)
        debug_lines = []
        if self.per_camera_render:
            debug_lines.append("")
            debug_lines.append("  Per-Camera Breakdown:")
            for cam_name in sorted(self.per_camera_render.keys()):
                render_stats = self.per_camera_render[cam_name]
                publish_stats = self.per_camera_publish[cam_name]
                cam_info = self.per_camera_info.get(cam_name, "")
                frame_count = self.per_camera_frame_count.get(cam_name, 0)
                target_rate = self.per_camera_target_rate.get(cam_name, 30.0)
                
                # Calculate per-camera Hz using sim time
                cam_sim_hz = frame_count / elapsed_ros if elapsed_ros > 0 else 0.0
                cam_real_hz = frame_count / elapsed_wall if elapsed_wall > 0 else 0.0
                
                # Format: cam_name (640x480 | frame_id | cx:120 cy:120 fx:100 fy:100)
                if cam_info:
                    debug_lines.append(f"    |-- {cam_name} ({cam_info}):")
                else:
                    debug_lines.append(f"    |-- {cam_name}:")
                
                # Show Hz with target comparison
                hz_status = "✓" if abs(cam_sim_hz - target_rate) < 2.0 else "⚠"
                debug_lines.append(f"        |-- Rate: {cam_sim_hz:.1f} Hz (target: {target_rate:.0f} Hz) {hz_status}  |  Real: {cam_real_hz:.1f} Hz")
                
                mean_r, std_r, _, _, count_r = render_stats.get_stats()
                mean_p, std_p, _, _, count_p = publish_stats.get_stats()
                if count_r > 0:
                    debug_lines.append(f"        |-- Render: {mean_r:.2f}ms ±{std_r:.2f}")
                if count_p > 0:
                    debug_lines.append(f"        |-- Publish: {mean_p:.2f}ms ±{std_p:.2f}")
        
        # Fine-grained profiling from render engine (DEBUG level)
        if self._render_engine is not None and hasattr(self._render_engine, 'get_profiling_stats'):
            try:
                profiling = self._render_engine.get_profiling_stats()
                if any(s['count'] > 0 for s in profiling.values()):
                    debug_lines.append("")
                    debug_lines.append("  Render Backend Profiling:")
                    for stat_name, stats in sorted(profiling.items()):
                        if stats['count'] > 0:
                            debug_lines.append(f"    |-- {stat_name}: {stats['mean']:.3f}ms ±{stats['std']:.3f}  [min:{stats['min']:.3f} max:{stats['max']:.3f}] ({stats['count']} calls)")
            except Exception:
                pass
        
        # ROS spin
        lines.append("")
        lines.append(fmt_stats("ROS Spin", self.ros_spin))
        if self.viewer_frame.get_stats()[4] > 0:
            lines.append(fmt_stats("Viewer Frame", self.viewer_frame))
        
        # ---- Memory section (lightweight — only RSS) ----
        lines.append("")
        lines.append("  Memory:")
        rss_kb = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
        rss_mb = rss_kb / 1024.0
        rss_delta = rss_mb - self._rss_at_last_print_mb
        rss_total_delta = rss_mb - self._rss_at_start_mb
        self._rss_samples.append(rss_mb)
        lines.append(f"    RSS: {rss_mb:,.0f} MB  (Δ since last: {rss_delta:+,.1f} MB | Δ since start: {rss_total_delta:+,.1f} MB)")
        
        self._rss_at_last_print_mb = rss_mb
        
        lines.append("=" * WIDTH)
        lines.append("")
        
        # Print main report at INFO level
        report = "\n".join(lines)
        if self._logger is not None:
            self._logger.info(report)
        else:
            print(report)
        
        # Print debug info at DEBUG level
        if debug_lines:
            debug_report = "\n".join(debug_lines)
            if self._logger is not None:
                self._logger.debug(debug_report)
            else:
                print(debug_report)
        
        # Reset timing
        self._last_print_time_wall = now_wall
        self._last_print_time_ros = now_ros
        self._frame_count = 0
        self._state_count = 0
        
        # Reset render engine profiling
        if self._render_engine is not None and hasattr(self._render_engine, 'reset_profiling'):
            try:
                self._render_engine.reset_profiling()
            except Exception:
                pass
        
        # Reset all stats
        self.main_loop.reset()
        self.scene_parsing.reset()
        self.add_objects.reset()
        self.update_objects.reset()
        self.render_total.reset()
        self.render_camera.reset()
        self.get_images.reset()
        self.image_to_msg.reset()
        self.publish.reset()
        self.ros_spin.reset()
        self.viewer_frame.reset()
        
        for stats in self.per_camera_render.values():
            stats.reset()
        for stats in self.per_camera_publish.values():
            stats.reset()
        for cam_name in self.per_camera_frame_count:
            self.per_camera_frame_count[cam_name] = 0


class Timer:
    """Context manager for timing code blocks."""
    
    def __init__(self, stats: TimingStats):
        self._stats = stats
        self._start = 0.0
    
    def __enter__(self):
        self._start = time.perf_counter()
        return self
    
    def __exit__(self, *args):
        elapsed_ms = (time.perf_counter() - self._start) * 1000.0
        self._stats.record(elapsed_ms)
        return False


# =============================================================================
# Camera Configuration
# =============================================================================

class CameraConfig:
    """Configuration for a render camera."""
    
    def __init__(
        self,
        name: str,
        frame_id: str,
        width: int = 640,
        height: int = 480,
        fx: float = 525.0,
        fy: float = 525.0,
        cx: Optional[float] = None,
        cy: Optional[float] = None,
        near: float = 0.01,
        far: float = 100.0,
        publish_color: bool = True,
        publish_depth: bool = True,
        publish_rate: float = 30.0,
        supersample: int = 1,
    ):
        self.name = name
        self.frame_id = frame_id
        self.width = width
        self.height = height
        self.fx = fx
        self.fy = fy
        self.cx = cx if cx is not None else width / 2.0
        self.cy = cy if cy is not None else height / 2.0
        self.near = near
        self.far = far
        self.publish_color = publish_color
        self.publish_depth = publish_depth
        self.publish_rate = publish_rate
        self.supersampler = Supersampler(supersample)
    
    def to_intrinsics(self) -> CameraIntrinsics:
        """Convert to CameraIntrinsics."""
        return CameraIntrinsics(
            width=self.width,
            height=self.height,
            fx=self.fx,
            fy=self.fy,
            cx=self.cx,
            cy=self.cy,
            near=self.near,
            far=self.far,
        )
    
    @classmethod
    def from_dict(cls, name: str, data: dict) -> 'CameraConfig':
        """Create from dictionary."""
        return cls(
            name=name,
            frame_id=data.get('frame_id', f'{name}_optical_frame'),
            width=data.get('width', 640),
            height=data.get('height', 480),
            fx=data.get('fx', 525.0),
            fy=data.get('fy', 525.0),
            cx=data.get('cx'),
            cy=data.get('cy'),
            near=data.get('near', 0.01),
            far=data.get('far', 100.0),
            publish_color=data.get('publish_color', True),
            publish_depth=data.get('publish_depth', True),
            publish_rate=data.get('publish_rate', 30.0),
            supersample=data.get('supersample', 1),
        )


class RenderEngineNode(Node):
    """
    ROS2 node for the render engine.
    
    This node:
    1. Subscribes to /simulation_state topic
    2. Updates the render engine scene from SimulationState messages
    3. Renders camera images at configured rate
    4. Publishes camera images to standard ROS2 topics
    
    Parameters:
        backend (str): Render backend to use ('auto', 'pyrender', or 'sapien')
        config_file (str): Path to YAML configuration file
        simulation_state_topic (str): Topic name for SimulationState messages
        render_mode (str): 'sync' (render on state update) or 'async' (fixed rate)
    """
    
    def __init__(self):
        super().__init__('render_engine_node')
        
        # Declare parameters
        self.declare_parameter('backend', 'pyrender')
        self.declare_parameter('config_file', '')
        self.declare_parameter('simulation_state_topic', '/simulation_state')
        self.declare_parameter('image_transport', 'rclpy')  # 'rclpy' or 'native' (rpp_render_publisher)
        self.declare_parameter('color_transport', 'raw')    # 'raw' or 'compressed' (native sink)
        self.declare_parameter('depth_transport', 'raw')    # 'raw' or 'compressedDepth' (native sink)
        self.declare_parameter('depth_format', 'rvl')       # 'rvl' or 'png' (compressedDepth)
        self.declare_parameter('render_mode', 'async')  # 'sync' or 'async' (async = fixed rate, independent of physics)
        self.declare_parameter('render_rate', 30.0)  # Hz for async mode
        self.declare_parameter('enable_telemetry', True)
        # Interactive viewer window (SAPIEN backend)
        self.declare_parameter('show_gui', False)
        self.declare_parameter('viewer_rate', 30.0)
        self.declare_parameter('viewer_width', 1280)
        self.declare_parameter('viewer_height', 720)
        self.declare_parameter('viewer_eye', [1.8, -1.2, 1.3])
        self.declare_parameter('viewer_target', [0.0, 0.0, 0.3])
        self.declare_parameter('viewer_show_contacts', False)
        self.declare_parameter('viewer_show_collisions', False)
        self.declare_parameter('viewer_show_cameras', False)
        
        # Get parameters
        self._backend_name = self.get_parameter('backend').value
        self._config_file = self.get_parameter('config_file').value
        self._sim_state_topic = self.get_parameter('simulation_state_topic').value
        self._image_transport = self.get_parameter('image_transport').value
        self._color_transport = self.get_parameter('color_transport').value
        self._depth_transport = self.get_parameter('depth_transport').value
        self._depth_format = self.get_parameter('depth_format').value
        self._image_sink: Optional[ImageSink] = None
        self._render_mode = self.get_parameter('render_mode').value
        self._render_rate = self.get_parameter('render_rate').value
        self._enable_telemetry = self.get_parameter('enable_telemetry').value
        
        # Initialize render engine
        self._engine: Optional[GenericRenderEngine] = None
        self._cameras: Dict[str, CameraConfig] = {}
        
        # Pre-allocated messages (optimization: avoid re-creating each frame)
        self._header_cache: Dict[str, Header] = {}  # Reusable headers per camera
        
        # Track if anyone is subscribed (for lazy computation)
        self._has_depth_subscriber: Dict[str, bool] = {}
        self._has_color_subscriber: Dict[str, bool] = {}
        
        # Per-camera render rate limiting
        self._camera_last_render: Dict[str, float] = {}  # cam_name -> last render time (sec)
        self._camera_serial: Dict[str, int] = {}          # cam_name -> number of renders
        # Each camera renders and publishes at its own publish_rate.
        self._publish_schedule = PublishSchedule()
        
        # Pre-allocated camera pose matrix (reused in TF updates)
        self._cam_pose_buf: np.ndarray = np.eye(4, dtype=np.float64)
        self._cam_quat_buf: np.ndarray = np.empty(4, dtype=np.float64)
        
        # TF buffer for camera poses - use short cache to minimize latency.
        if HAS_TF2:
            from rclpy.duration import Duration
            # Only cache 0.5 seconds of transforms - we only need the latest
            self._tf_buffer = Buffer(cache_time=Duration(seconds=0.5))
            self._tf_listener = TransformListener(self._tf_buffer, self)
        else:
            self._tf_buffer = None
            self._tf_listener = None
        
        # State tracking
        self._last_render_time = self.get_clock().now()
        self._last_state_stamp = None
        self._state_received = False
        
        # Pre-allocated LinkState pools to avoid per-frame dataclass allocations
        # body_name -> [LinkState, ...]
        self._link_state_pool: Dict[str, List[LinkState]] = {}
        
        # Main-loop render timing (set properly in _setup_render_timer)
        self._render_period = 1.0 / max(self._render_rate, 1.0)
        self._next_render_time = 0.0
        
        # Telemetry (pass logger and clock for ROS time-based Hz calculations)
        self._telemetry = TelemetryManager(logger=self.get_logger(), clock=self.get_clock())
        self._known_bodies: set = set()  # Track which bodies have been added
        # Cameras on posed links take their pose from the simulation state.
        self._camera_mounts = CameraMounts()
        
        # Camera frame times, for the camera rate on the viewer display
        self._camera_frame_times: deque = deque(maxlen=120)
        self._camera_publish_times: Dict[str, deque] = {}

        # Initialize
        self._init_render_engine()
        self._viewer = self._create_viewer()
        
        # Set render engine reference in telemetry for GPU info and profiling
        self._telemetry.set_render_engine(self._engine)
        
        self._load_config()
        self._setup_subscriptions()
        self._setup_render_timer()
        self._setup_telemetry_timer()
        
        self.get_logger().info(f"RenderEngineNode started with backend: {self._backend_name}")
    
    def _setup_telemetry_timer(self):
        """Set up telemetry print timer.
        
        Uses a 5-second interval to keep the timer callback lightweight
        relative to the main loop.  Timers have priority over subscriptions
        in SingleThreadedExecutor, so a fast-firing telemetry timer can
        starve TF / SimState processing.
        """
        if self._enable_telemetry:
            self.create_timer(5.0, self._telemetry_timer_callback)
    
    def _telemetry_timer_callback(self):
        """Print telemetry periodically."""
        if self._enable_telemetry:
            self._telemetry.print_and_reset()
    
    def _init_render_engine(self):
        """Initialize the render engine based on configuration."""
        requested = self._backend_name
        self._backend_name = resolve_backend(requested)
        if requested == 'auto':
            self.get_logger().info(f"Backend 'auto' resolved to '{self._backend_name}'")
        available = get_available_backends()
        
        if self._backend_name not in available:
            self.get_logger().error(f"Unknown backend: {self._backend_name}. Available: {list(available.keys())}")
            raise ValueError(f"Unknown backend: {self._backend_name}")
        
        if not available.get(self._backend_name):
            self.get_logger().error(f"Backend '{self._backend_name}' not available (missing dependencies)")
            raise RuntimeError(f"Backend '{self._backend_name}' not installed")
        
        self._engine = create_render_engine(self._backend_name)
        
        # Start the engine
        if not self._engine.start():
            self.get_logger().error("Failed to start render engine")
            raise RuntimeError("Failed to start render engine")
        
        caps = self._engine.get_capabilities()
        self.get_logger().info(f"Render engine capabilities: offscreen={caps.supports_offscreen}, "
                              f"interactive={caps.supports_interactive}, "
                              f"headless_backend={caps.headless_backend}")
    
    def _create_viewer(self) -> Optional[Any]:
        """Open the interactive viewer (a ``ViewerBridge``) when show_gui is set."""
        if not self.get_parameter('show_gui').value:
            return None
        # Imported here: the viewer needs the drag and status messages, headless rendering not.
        from psv_core.viewer.viewer_bridge import create_viewer_bridge
        param = lambda name: self.get_parameter(name).value  # noqa: E731
        return create_viewer_bridge(
            self, self._engine, self._sim_state_topic, float(param('viewer_rate')),
            (param('viewer_width'), param('viewer_height')), param('viewer_eye'),
            param('viewer_target'), bool(param('viewer_show_contacts')),
            bool(param('viewer_show_collisions')), bool(param('viewer_show_cameras')),
            self._viewer_cameras)

    def _viewer_cameras(self, poses: bool = True) -> Dict[str, Any]:
        """The simulated cameras with their publish rate and, if asked, their pose."""
        from psv_core.viewer.scene_data import CameraOverlay
        return {
            name: CameraOverlay(name=name, frame_id=config.frame_id,
                                pose=self._camera_pose(name, config.frame_id) if poses
                                else None,
                                width=config.width, height=config.height, fx=config.fx,
                                fy=config.fy, cx=config.cx, cy=config.cy,
                                rate=self._publish_rate(name),
                                encoding=encoding, topic=topic,
                                image=self._engine.last_color_image(name),
                                serial=self._camera_serial.get(name, 0))
            for name, config in self._cameras.items()
            for encoding, topic in [self._published_image(name, config)]
        }

    @staticmethod
    def _published_image(name: str, config: Any) -> Tuple[str, str]:
        """Encoding and topic of the image a camera publishes, as the image sinks name them."""
        if config.publish_color:
            return 'rgb8', f'/{name}/color/image_raw'
        if config.publish_depth:
            return '16UC1', f'/{name}/depth/image_raw'
        return '', ''

    def _publish_rate(self, cam_name: str) -> Optional[float]:
        """Images per second published by a camera, 0 when it stopped, None before two."""
        times = self._camera_publish_times.get(cam_name)
        if times is None or len(times) < 2:
            return None
        if time.perf_counter() - times[-1] > 1.0:
            return 0.0
        return (len(times) - 1) / (times[-1] - times[0])

    def camera_rate(self) -> Optional[float]:
        """Camera frames per second over the last frames, or None before two frames."""
        times = self._camera_frame_times
        if len(times) < 2:
            return None
        if time.perf_counter() - times[-1] > 1.0:
            return 0.0  # no camera has subscribers
        return (len(times) - 1) / (times[-1] - times[0])

    def update_viewer_if_due(self) -> None:
        """Draw a viewer frame when one is due (main loop)."""
        if self._viewer is None:
            return
        frame_ms = self._viewer.update_if_due(self.camera_rate())
        if frame_ms is not None:
            self._telemetry.viewer_frame.record(frame_ms)

    def _load_config(self):
        """Load configuration from YAML file."""
        if not self._config_file:
            self.get_logger().info("No config file specified, using defaults")
            return
        
        if not os.path.exists(self._config_file):
            self.get_logger().warn(f"Config file not found: {self._config_file}")
            return
        
        try:
            config = load_scene_config(self._config_file)
            
            # Load camera configurations
            if 'cameras' in config:
                for cam_data in config['cameras']:
                    cam_name = cam_data.get('name', f'camera_{len(self._cameras)}')
                    cam_config = CameraConfig.from_dict(cam_name, cam_data)
                    self._cameras[cam_name] = cam_config
                    self._setup_camera(cam_config)
            
            # Load sensor cameras (from physics_sim format)
            if 'bodies' in config:
                for body in config['bodies']:
                    if 'sensors' in body:
                        for sensor in body['sensors']:
                            if sensor.get('type') == 'camera':
                                cam_name = sensor.get('name', f'camera_{len(self._cameras)}')
                                params = sensor.get('params', {})
                                cam_config = CameraConfig(
                                    name=cam_name,
                                    frame_id=sensor.get('frame_id', f'{cam_name}_optical_frame'),
                                    width=params.get('width', 640),
                                    height=params.get('height', 480),
                                    fx=params.get('fx', 525.0),
                                    fy=params.get('fy', 525.0),
                                    cx=params.get('cx'),
                                    cy=params.get('cy'),
                                    near=params.get('near', 0.01),
                                    far=params.get('far', 100.0),
                                    publish_color=params.get('publish_color', True),
                                    publish_depth=params.get('publish_depth', True),
                                    publish_rate=params.get('publish_rate', 30.0),
                                    supersample=params.get('supersample', 1),
                                )
                                self._cameras[cam_name] = cam_config
                                self._setup_camera(cam_config)
            
            self.get_logger().info(f"Loaded config with {len(self._cameras)} cameras")
            
        except Exception as e:
            self.get_logger().error(f"Failed to load config: {e}")
    
    def _setup_camera(self, cam_config: CameraConfig):
        """Set up a camera in the render engine and create publishers."""
        # Add camera to render engine
        if self._engine is not None:
            self._engine.add_camera(
                name=cam_config.name,
                frame_id=cam_config.frame_id,
                intrinsics=cam_config.supersampler.intrinsics(cam_config.to_intrinsics()),
            )
        
        # Register camera config for telemetry display
        self._telemetry.register_camera_config(cam_config.name, {
            'width': cam_config.width,
            'height': cam_config.height,
            'frame_id': cam_config.frame_id,
            'cx': cam_config.cx,
            'cy': cam_config.cy,
            'fx': cam_config.fx,
            'fy': cam_config.fy,
            'publish_rate': cam_config.publish_rate,
        })
        
        self._get_image_sink().add_camera(cam_config)
    
    def _setup_subscriptions(self):
        """Set up ROS2 subscriptions.
        
        Uses QoS depth=1 to always process only the most recent state,
        preventing lag when the renderer is slower than the state publisher.
        """
        qos = QoSProfile(depth=1)
        
        self.create_subscription(
            SimulationState,
            self._sim_state_topic,
            self._simulation_state_callback,
            qos,
        )
        
        self.get_logger().info(f"Subscribed to {self._sim_state_topic}")
    
    def _setup_render_timer(self):
        """Set up render timing for async mode.
        
        Rendering is driven from the main loop instead of a ROS timer to
        prevent timer-priority starvation of TF subscription callbacks.
        (ROS2 SingleThreadedExecutor prioritises ready timers over
        subscriptions; when the GPU render exceeds the timer period the
        timer is permanently overdue and TF callbacks never execute.)
        """
        if self._render_mode == 'async':
            self._render_period = 1.0 / self._render_rate
            self._next_render_time = 0.0  # render as soon as first state arrives
            self.get_logger().info(f"Async rendering at {self._render_rate} Hz (main-loop driven)")
    
    def _simulation_state_callback(self, msg: SimulationState):
        """Handle incoming SimulationState messages."""
        if self._engine is None:
            return
        
        main_loop_start = time.perf_counter()
        
        # Update scene from message with telemetry
        with Timer(self._telemetry.scene_parsing):
            self._update_scene_from_state(msg)

        if msg.header.stamp.sec != 0 or msg.header.stamp.nanosec != 0:
            self._last_state_stamp = msg.header.stamp
        self._state_received = True
        self._telemetry.increment_state()
        if self._viewer is not None:
            self._viewer.on_state(msg)
        
        # Sync rendering: render on each state update
        if self._render_mode == 'sync':
            self._render_and_publish()
        
        # Record main loop time
        main_loop_ms = (time.perf_counter() - main_loop_start) * 1000.0
        self._telemetry.main_loop.record(main_loop_ms)
    
    def _remove_absent_bodies(self, present: set):
        """Drop the bodies the simulation no longer lists, so the cameras stop drawing them."""
        for name in [n for n in self._known_bodies if n not in present]:
            self._engine.remove_body(name)
            self._known_bodies.discard(name)
            self._link_state_pool.pop(name, None)
            self._camera_mounts.remove_body(name)

    def _update_scene_from_state(self, msg: SimulationState):
        """Update scene from SimulationState with detailed telemetry.
        
        Uses pre-allocated LinkState pools to avoid creating new dataclass
        instances on every frame (~30Hz × N_links allocations eliminated).
        """
        self._remove_absent_bodies({obj.name for obj in msg.objects})
        for obj in msg.objects:
            # Check if this is a new body
            if obj.name not in self._known_bodies:
                self._camera_mounts.add_body(
                    obj.name, obj.urdf_path, [link.name for link in obj.links],
                    {name: config.frame_id for name, config in self._cameras.items()})
                # Adding new object
                with Timer(self._telemetry.add_objects):
                    success = self._engine.add_body(obj.name, obj.urdf_path if obj.urdf_path else "")
                    if success:
                        self._known_bodies.add(obj.name)
                        self.get_logger().debug(f"Added body '{obj.name}' to render scene")
                    else:
                        self._known_bodies.add(obj.name)
                        self.get_logger().debug(f"Registered body '{obj.name}' for dynamic mesh creation")
            
            # Update existing object — reuse LinkState pool
            with Timer(self._telemetry.update_objects):
                n_links = len(obj.links)
                # Grow pool if needed (one-time per body)
                if obj.name not in self._link_state_pool:
                    self._link_state_pool[obj.name] = []
                pool = self._link_state_pool[obj.name]
                while len(pool) < n_links:
                    pool.append(LinkState(
                        name="", position=(0,0,0), orientation=(0,0,0,1)))
                
                link_states = pool[:n_links]
                camera_links = self._camera_mounts.links_of(obj.name)
                for i, link in enumerate(obj.links):
                    ls = link_states[i]
                    ls.name = link.name
                    ls.position = (link.pose.position.x, link.pose.position.y, link.pose.position.z)
                    ls.orientation = (
                        link.pose.orientation.x,
                        link.pose.orientation.y,
                        link.pose.orientation.z,
                        link.pose.orientation.w,
                    )
                    ls.scale = (link.scale.x, link.scale.y, link.scale.z)
                    ls.mesh_resource = link.mesh_resource
                    ls.visual_offset_position = (
                        link.visual_offset.position.x,
                        link.visual_offset.position.y,
                        link.visual_offset.position.z,
                    )
                    ls.visual_offset_orientation = (
                        link.visual_offset.orientation.x,
                        link.visual_offset.orientation.y,
                        link.visual_offset.orientation.z,
                        link.visual_offset.orientation.w,
                    )
                    if ls.name in camera_links:
                        self._camera_mounts.set_link_pose(obj.name, ls.name, ls.position,
                                                          ls.orientation)
                
                self._engine.update_link_poses(obj.name, link_states)
    
    def render_if_due(self):
        """Render one frame if enough time has elapsed (async mode).
        
        Called from the main loop after subscription callbacks have been
        processed, so the TF buffer always contains fresh transforms.
        """
        if self._render_mode != 'async' or not self._state_received:
            return
        if self._engine is None:
            return
        now = time.perf_counter()
        if now >= self._next_render_time:
            self._render_and_publish()
            # Advance the schedule by one period, so the rate is capped at the
            # render rate. A render longer than the period makes the next one
            # due at once, so the rate follows the render time instead of
            # render time plus one period. spin_once still runs between renders.
            self._next_render_time = max(self._next_render_time + self._render_period,
                                         time.perf_counter())
    
    def _render_and_publish(self):
        """Render all cameras and publish images.
        
        Optimizations:
        - Per-camera rate limiting to spread rendering load
        - Lazy evaluation: skip rendering if no subscribers
        - Pre-cached CameraInfo messages (only timestamp updated)
        - Conditional depth conversion (only if subscribers)
        - Per-camera rate limiting (only in async mode, sync mode renders every update)
        """
        if self._engine is None:
            return
        
        render_total_start = time.perf_counter()
        
        now = self.get_clock().now()
        now_sec = now.nanoseconds / 1e9
        # Stamp images with the SimulationState that produced the rendered poses.
        stamp = (self._last_state_stamp if self._last_state_stamp is not None
                 else now.to_msg())
        
        cameras_rendered = 0
        
        # Pass 1: cameras with subscribers whose publish slot is due, and their TF poses
        active = []
        now_perf = time.perf_counter()
        for cam_name, cam_config in self._cameras.items():
            # Check if anyone is subscribed (lazy evaluation)
            has_color_sub, has_depth_sub = self._has_subscribers(cam_name)
            if not has_color_sub and not has_depth_sub:
                continue  # No subscribers, skip rendering entirely
            if not self._publish_schedule.due(cam_name, cam_config.publish_rate, now_perf):
                continue
            
            self._camera_last_render[cam_name] = now_sec
            cameras_rendered += 1
            
            self._update_camera_pose(cam_name, cam_config.frame_id)
            active.append((cam_name, cam_config, has_color_sub, has_depth_sub))
        
        # Pass 2: render all active cameras from one state, as one batch
        renders = {}
        if active:
            names = [entry[0] for entry in active]
            render_start = time.perf_counter()
            with Timer(self._telemetry.render_camera):
                renders = self._engine.render_cameras(names)
            per_camera_ms = (time.perf_counter() - render_start) * 1000.0 / len(names)
        
        # Pass 3: publish each camera's images
        for cam_name, cam_config, has_color_sub, has_depth_sub in active:
            cam_render_stats, cam_publish_stats = self._telemetry.get_camera_stats(cam_name)
            cam_render_stats.record(per_camera_ms)
            color, depth = renders.get(cam_name, (None, None))
            
            if color is None and depth is None:
                continue
            color, depth = cam_config.supersampler(color if has_color_sub else None,
                                                   depth if has_depth_sub else None)
            
            publish_start = time.perf_counter()
            with Timer(self._telemetry.publish):
                self._get_image_sink().publish(cam_name, color, depth, stamp)
            
            self._camera_serial[cam_name] = self._camera_serial.get(cam_name, 0) + 1
            # Record per-camera publish time and increment frame count
            cam_publish_stats.record((time.perf_counter() - publish_start) * 1000.0)
            self._telemetry.increment_camera_frame(cam_name)
            self._camera_publish_times.setdefault(cam_name, deque(maxlen=60)).append(
                time.perf_counter())
        
        # Record total render time (only if we rendered at least one camera)
        if cameras_rendered > 0:
            render_total_ms = (time.perf_counter() - render_total_start) * 1000.0
            self._telemetry.render_total.record(render_total_ms)
            self._telemetry.increment_frame()
            self._camera_frame_times.append(time.perf_counter())
    
    def _update_camera_pose(self, cam_name: str, frame_id: str):
        """Place a camera in the render scene, when its pose is known."""
        if self._engine is None:
            return
        pose = self._camera_pose(cam_name, frame_id)
        if pose is not None:
            self._engine.update_camera_pose(cam_name, pose)

    def _camera_pose(self, cam_name: str, frame_id: str) -> Optional[np.ndarray]:
        """Camera-to-world pose, OpenGL convention; None without one.

        A camera mounted on a posed link follows the simulation state the
        robot is drawn from; any other camera follows TF.
        """
        pose = self._camera_mounts.pose(cam_name)
        if pose is not None:
            return ros_to_opengl_camera(pose)
        return self._lookup_camera_pose(frame_id)

    def _lookup_camera_pose(self, frame_id: str) -> Optional[np.ndarray]:
        """Camera-to-world pose of a camera frame from TF, OpenGL convention; None without TF.

        Uses pre-allocated pose matrix (_cam_pose_buf) and quaternion buffer
        (_cam_quat_buf) to avoid creating new numpy arrays every frame.
        """
        if self._tf_buffer is None:
            return None
        
        try:
            transform = self._tf_buffer.lookup_transform(
                'world',  # or 'map'
                frame_id,
                rclpy.time.Time(),
            )
            
            # Convert to 4x4 matrix — reuse pre-allocated buffers
            t = transform.transform.translation
            q = transform.transform.rotation
            
            pose = self._cam_pose_buf
            pose[0, 1] = 0.0; pose[0, 2] = 0.0; pose[0, 3] = 0.0
            pose[1, 0] = 0.0; pose[1, 2] = 0.0; pose[1, 3] = 0.0
            pose[2, 0] = 0.0; pose[2, 1] = 0.0; pose[2, 3] = 0.0
            pose[3, 0] = 0.0; pose[3, 1] = 0.0; pose[3, 2] = 0.0
            pose[0, 0] = 1.0; pose[1, 1] = 1.0; pose[2, 2] = 1.0; pose[3, 3] = 1.0
            
            pose[0, 3] = t.x
            pose[1, 3] = t.y
            pose[2, 3] = t.z
            
            # Inline quaternion to rotation matrix (avoids scipy import + object creation)
            qx, qy, qz, qw = q.x, q.y, q.z, q.w
            # Normalize
            n = qx*qx + qy*qy + qz*qz + qw*qw
            if n > 0.0:
                s = 2.0 / n
            else:
                s = 0.0
            wx = s * qw * qx; wy = s * qw * qy; wz = s * qw * qz
            xx = s * qx * qx; xy = s * qx * qy; xz = s * qx * qz
            yy = s * qy * qy; yz = s * qy * qz; zz = s * qz * qz
            
            pose[0, 0] = 1.0 - (yy + zz)
            pose[0, 1] = xy - wz
            pose[0, 2] = xz + wy
            pose[1, 0] = xy + wz
            pose[1, 1] = 1.0 - (xx + zz)
            pose[1, 2] = yz - wx
            pose[2, 0] = xz - wy
            pose[2, 1] = yz + wx
            pose[2, 2] = 1.0 - (xx + yy)
            
            # Convert from ROS optical frame (X-right, Y-down, Z-forward)
            # to OpenGL camera convention (X-right, Y-up, Z-back) for pyrender
            return ros_to_opengl_camera(pose)
            
        except TransformException:
            return None  # TF not available yet
    
    def _get_image_sink(self) -> ImageSink:
        """The sink of the chosen image transport, created on first use."""
        if self._image_sink is None:
            self._image_sink = create_image_sink(
                self,
                self._image_transport,
                color_transport=self._color_transport,
                depth_transport=self._depth_transport,
                depth_format=self._depth_format,
            )
            self.get_logger().info(
                f"Image transport: {self._image_transport} "
                f"(color={self._color_transport}, depth={self._depth_transport}"
                f"{'/' + self._depth_format if self._depth_transport == 'compressedDepth' else ''})"
            )
        return self._image_sink
    
    def _has_subscribers(self, cam_name: str) -> tuple:
        """Check if color/depth topics have subscribers (for lazy evaluation).
        
        Returns (has_color_sub, has_depth_sub)
        """
        return self._get_image_sink().subscribers(cam_name)
    
    def destroy_node(self):
        """Clean up when node is destroyed."""
        try:
            if self._viewer is not None:
                self._viewer.close()
        except Exception:
            pass
        try:
            if self._image_sink is not None:
                self._image_sink.close()
        except Exception:
            pass
        try:
            if self._engine is not None:
                self._engine.stop()
        except Exception as e:
            print(f"[RenderEngineNode] Error stopping engine: {e}")
        try:
            super().destroy_node()
        except Exception as e:
            print(f"[RenderEngineNode] Error destroying node: {e}")


def main(args=None):
    """Main entry point."""
    rclpy.init(args=args)
    node = None
    
    try:
        node = RenderEngineNode()
        
        # Main loop: process ROS callbacks then render when due.
        # Rendering is NOT done in a timer callback because ROS2's
        # SingleThreadedExecutor prioritises timers over subscriptions;
        # a timer that is always overdue (render > period) would starve
        # TF callbacks, leaving the camera pose permanently stale.
        executor = rclpy.executors.SingleThreadedExecutor()
        executor.add_node(node)
        while rclpy.ok():
            spin_start = time.perf_counter()
            # Drain every ready callback: one callback per pass lets the high-rate TF and
            # state messages queue behind each other, so the renderer used stale state.
            # Stop as soon as the wait set reports no more ready work instead of running
            # all 32 empty wait cycles.
            for _ in range(32):
                try:
                    handler, _, _ = executor.wait_for_ready_callbacks(timeout_sec=0.0)
                except (rclpy.executors.TimeoutException,
                        rclpy.executors.ShutdownException,
                        rclpy.executors.ConditionReachedException):
                    break
                handler()
                if handler.exception() is not None:
                    raise handler.exception()
                handler.result()
            spin_ms = (time.perf_counter() - spin_start) * 1000.0
            node._telemetry.ros_spin.record(spin_ms)
            
            # Render if the async period has elapsed
            node.render_if_due()
            node.update_viewer_if_due()
            
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f"Error: {e}")
        import traceback
        traceback.print_exc()
    finally:
        # Clean up node first
        if node is not None:
            try:
                node.destroy_node()
            except Exception:
                pass
        # Then shutdown rclpy (check if still valid)
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()