# Copyright (c) 2025 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""
Multi-process render engine launcher.

This module launches one render engine process per camera for parallel rendering.
Each camera gets its own isolated render context, which:
- Enables true parallel rendering across CPU cores / GPU contexts
- Isolates failures (one camera crash doesn't affect others)
- Simplifies per-camera rate limiting
- Scales better with many cameras

Usage:
    ros2 run physics_sim_view render_engine_launcher --ros-args \\
        -p config_file:=/path/to/scene.yaml \\
        -p backend:=pyrender
"""

import os
import sys
import re
import signal
import yaml
import tempfile
import subprocess
import threading
from typing import Dict, List, Optional, Any
from dataclasses import dataclass, field

import rclpy
from rclpy.node import Node

from physics_sim_scene.scene_config import load_scene_config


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


@dataclass
class CameraProcess:
    """Tracks a spawned camera render process."""
    name: str
    process: subprocess.Popen
    config_file: str  # Temporary config file for this camera
    output_thread: Optional[threading.Thread] = field(default=None)


class RenderEngineLauncher(Node):
    """
    Launcher node that spawns one render engine process per camera.
    
    This node:
    1. Reads the simulation config file
    2. Extracts camera configurations
    3. Creates a temporary config file for each camera (with only that camera)
    4. Spawns a render_engine_node process for each camera
    5. Monitors and restarts crashed processes
    
    Parameters:
        config_file (str): Path to YAML configuration file with cameras
        backend (str): Render backend to use ('pyrender' or 'warp')
        simulation_state_topic (str): Topic name for SimulationState messages
        render_mode (str): 'sync' or 'async'
        render_rate (float): Render rate in Hz for async mode
        enable_telemetry (bool): Enable per-process telemetry
        restart_on_crash (bool): Automatically restart crashed camera processes
        camera_filter (str): Comma-separated list of camera names to spawn (empty = all)
    """
    
    def __init__(self):
        super().__init__('render_engine_launcher')
        
        # Declare parameters (same as render_engine_node for compatibility)
        # Note: use_sim_time is a built-in ROS parameter, don't declare it
        self.declare_parameter('config_file', '')
        self.declare_parameter('backend', 'pyrender')
        self.declare_parameter('simulation_state_topic', '/simulation_state')
        self.declare_parameter('render_mode', 'async')  # async = fixed rate, independent of physics
        self.declare_parameter('render_rate', 30.0)
        self.declare_parameter('enable_telemetry', False)
        self.declare_parameter('restart_on_crash', True)
        self.declare_parameter('camera_filter', '')  # Comma-separated camera names, empty = all
        # Get parameters
        self._config_file = self.get_parameter('config_file').value
        self._backend = self.get_parameter('backend').value
        self._sim_state_topic = self.get_parameter('simulation_state_topic').value
        self._render_mode = self.get_parameter('render_mode').value
        self._render_rate = self.get_parameter('render_rate').value
        self._enable_telemetry = self.get_parameter('enable_telemetry').value
        self._restart_on_crash = self.get_parameter('restart_on_crash').value
        self._camera_filter = self.get_parameter('camera_filter').value
        
        # Parse camera filter
        self._allowed_cameras: Optional[set] = None
        if self._camera_filter:
            self._allowed_cameras = set(c.strip() for c in self._camera_filter.split(',') if c.strip())
        
        # Track spawned processes
        self._camera_processes: Dict[str, CameraProcess] = {}
        self._temp_config_files: List[str] = []
        self._shutting_down = False
        
        # Load config and spawn camera processes
        self._load_and_spawn()
        
        # Set up monitoring timer
        self.create_timer(1.0, self._monitor_processes)
        
        self.get_logger().info(f"RenderEngineLauncher started with {len(self._camera_processes)} camera processes")
    
    def _load_and_spawn(self):
        """Load configuration and spawn a process per camera."""
        if not self._config_file:
            self.get_logger().error("No config_file specified")
            return
        
        if not os.path.exists(self._config_file):
            self.get_logger().error(f"Config file not found: {self._config_file}")
            return
        
        try:
            config = load_scene_config(self._config_file)
        except Exception as e:
            self.get_logger().error(f"Failed to load config: {e}")
            return
        
        # Extract cameras from config
        cameras = self._extract_cameras(config)
        
        if not cameras:
            self.get_logger().warn("No cameras found in config file")
            return
        
        # Apply camera filter if specified
        if self._allowed_cameras:
            filtered = {k: v for k, v in cameras.items() if k in self._allowed_cameras}
            self.get_logger().info(f"Camera filter applied: {len(filtered)}/{len(cameras)} cameras selected")
            cameras = filtered
        
        self.get_logger().info(f"Spawning {len(cameras)} camera processes: {list(cameras.keys())}")
        
        # Spawn a process for each camera
        for cam_name, cam_config in cameras.items():
            self._spawn_camera_process(cam_name, cam_config, config)
    
    def _extract_cameras(self, config: dict) -> Dict[str, dict]:
        """Extract camera configurations from the full config.
        
        Supports both formats:
        1. Top-level 'cameras' list
        2. Cameras in 'bodies/sensors' with type='camera'
        
        Returns:
            Dict mapping camera_name -> camera_config (params dict)
        """
        cameras = {}
        
        # Format 1: Top-level cameras list
        if 'cameras' in config:
            for cam_data in config['cameras']:
                name = cam_data.get('name', f'camera_{len(cameras)}')
                cameras[name] = cam_data
        
        # Format 2: Cameras in bodies/sensors
        if 'bodies' in config:
            for body in config['bodies']:
                if 'sensors' in body:
                    for sensor in body['sensors']:
                        if sensor.get('type') == 'camera':
                            name = sensor.get('name', f'camera_{len(cameras)}')
                            # Merge sensor-level and params-level data
                            cam_config = {
                                'frame_id': sensor.get('frame_id', f'{name}_optical_frame'),
                                **sensor.get('params', {}),
                            }
                            cameras[name] = cam_config
        
        return cameras
    
    def _create_single_camera_config(self, cam_name: str, cam_config: dict, 
                                      full_config: dict) -> str:
        """Create a temporary config file with only one camera.
        
        The config includes:
        - All bodies (needed for scene rendering)
        - Only the specified camera
        
        Returns:
            Path to the temporary config file
        """
        # Copy the full config but remove all cameras except ours
        single_cam_config = {}
        
        # Copy bodies, but modify sensors to only include our camera
        if 'bodies' in full_config:
            single_cam_config['bodies'] = []
            for body in full_config['bodies']:
                body_copy = dict(body)
                if 'sensors' in body:
                    # Filter sensors to only include our camera
                    body_copy['sensors'] = [
                        s for s in body['sensors']
                        if s.get('type') == 'camera' and s.get('name') == cam_name
                    ]
                single_cam_config['bodies'].append(body_copy)
        
        # Copy top-level cameras, filtered to only include our camera
        if 'cameras' in full_config:
            single_cam_config['cameras'] = [
                c for c in full_config['cameras']
                if c.get('name') == cam_name
            ]
        
        # Copy other top-level keys (e.g., robot_name, camera view settings)
        for key in full_config:
            if key not in ('bodies', 'cameras'):
                single_cam_config[key] = full_config[key]
        
        # Write to temp file
        fd, temp_path = tempfile.mkstemp(suffix=f'_{cam_name.replace("/", "_")}.yaml', prefix='render_')
        with os.fdopen(fd, 'w') as f:
            yaml.safe_dump(single_cam_config, f)
        
        self._temp_config_files.append(temp_path)
        return temp_path
    
    def _spawn_camera_process(self, cam_name: str, cam_config: dict, 
                               full_config: dict):
        """Spawn a render engine process for a single camera."""
        # Create single-camera config file
        temp_config = self._create_single_camera_config(cam_name, cam_config, full_config)
        
        # Build the ros2 run command with all parameters
        cmd = [
            'ros2', 'run', 'physics_sim_view', 'render_engine_node',
            '--ros-args',
            '-r', f'__node:=render_engine_{cam_name.replace("/", "_")}',
            '-p', f'backend:={self._backend}',
            '-p', f'config_file:={temp_config}',
            '-p', f'simulation_state_topic:={self._sim_state_topic}',
            '-p', f'render_mode:={self._render_mode}',
            '-p', f'render_rate:={self._render_rate}',
            '-p', f'enable_telemetry:={str(self._enable_telemetry).lower()}',
        ]
        
        self.get_logger().info(f"Spawning render process for camera '{cam_name}'")
        self.get_logger().debug(f"Command: {' '.join(cmd)}")
        
        try:
            # Spawn subprocess with pipe for output
            process = subprocess.Popen(
                cmd,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,  # Line buffered
                env=os.environ.copy(),
            )
            
            # Create thread to forward output
            output_thread = threading.Thread(
                target=self._forward_process_output,
                args=(cam_name, process),
                daemon=True,
            )
            output_thread.start()
            
            self._camera_processes[cam_name] = CameraProcess(
                name=cam_name,
                process=process,
                config_file=temp_config,
                output_thread=output_thread,
            )
            
            self.get_logger().info(f"Started render process for '{cam_name}' (PID: {process.pid})")
            
        except Exception as e:
            self.get_logger().error(f"Failed to spawn process for '{cam_name}': {e}")
    
    def _forward_process_output(self, cam_name: str, process: subprocess.Popen):
        """Forward subprocess output to this node's logger (runs in thread)."""
        try:
            for line in process.stdout:
                line = line.rstrip()
                if not line:
                    continue
                # Prefix with camera name and forward to stdout
                # Using print instead of logger to avoid ROS threading issues
                print(f"[{cam_name}] {line}", flush=True)
        except Exception:
            pass  # Process likely terminated
    
    def _monitor_processes(self):
        """Monitor spawned processes and restart if needed."""
        if self._shutting_down:
            return
        
        for cam_name, cam_proc in list(self._camera_processes.items()):
            retcode = cam_proc.process.poll()
            
            if retcode is not None:
                # Process has exited
                if retcode == 0:
                    self.get_logger().info(f"Render process '{cam_name}' exited normally")
                else:
                    self.get_logger().warn(f"Render process '{cam_name}' crashed with code {retcode}")
                    
                    if self._restart_on_crash:
                        self.get_logger().info(f"Restarting render process for '{cam_name}'...")
                        # Re-spawn using existing config file
                        self._respawn_camera_process(cam_name, cam_proc.config_file)
    
    def _respawn_camera_process(self, cam_name: str, config_file: str):
        """Respawn a crashed camera process."""
        cmd = [
            'ros2', 'run', 'physics_sim_view', 'render_engine_node',
            '--ros-args',
            '-r', f'__node:=render_engine_{cam_name.replace("/", "_")}',
            '-p', f'backend:={self._backend}',
            '-p', f'config_file:={config_file}',
            '-p', f'simulation_state_topic:={self._sim_state_topic}',
            '-p', f'render_mode:={self._render_mode}',
            '-p', f'render_rate:={self._render_rate}',
            '-p', f'enable_telemetry:={str(self._enable_telemetry).lower()}',
        ]
        
        try:
            process = subprocess.Popen(
                cmd,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,  # Line buffered
                env=os.environ.copy(),
            )
            
            # Create thread to forward output
            output_thread = threading.Thread(
                target=self._forward_process_output,
                args=(cam_name, process),
                daemon=True,
            )
            output_thread.start()
            
            self._camera_processes[cam_name] = CameraProcess(
                name=cam_name,
                process=process,
                config_file=config_file,
                output_thread=output_thread,
            )
            
            self.get_logger().info(f"Restarted render process for '{cam_name}' (PID: {process.pid})")
            
        except Exception as e:
            self.get_logger().error(f"Failed to respawn process for '{cam_name}': {e}")
    
    def _cleanup(self):
        """Clean up spawned processes and temp files."""
        self._shutting_down = True
        
        # Terminate all spawned processes
        for cam_name, cam_proc in self._camera_processes.items():
            if cam_proc.process.poll() is None:
                self.get_logger().info(f"Terminating render process '{cam_name}'...")
                cam_proc.process.terminate()
                try:
                    cam_proc.process.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    self.get_logger().warn(f"Force killing render process '{cam_name}'")
                    cam_proc.process.kill()
        
        # Clean up temp config files
        for temp_file in self._temp_config_files:
            try:
                if os.path.exists(temp_file):
                    os.unlink(temp_file)
            except Exception:
                pass
    
    def destroy_node(self):
        """Clean up when node is destroyed."""
        self._cleanup()
        super().destroy_node()


def main(args=None):
    """Main entry point."""
    rclpy.init(args=args)
    
    node = RenderEngineLauncher()
    
    # Handle SIGTERM/SIGINT gracefully
    def signal_handler(sig, frame):
        node.get_logger().info("Received shutdown signal, cleaning up...")
        node._cleanup()
        rclpy.shutdown()
        sys.exit(0)
    
    signal.signal(signal.SIGTERM, signal_handler)
    signal.signal(signal.SIGINT, signal_handler)
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
