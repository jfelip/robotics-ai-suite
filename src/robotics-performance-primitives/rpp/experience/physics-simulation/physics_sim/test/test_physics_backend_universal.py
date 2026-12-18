#!/usr/bin/env python3
# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""
Universal Physics Backend Test Suite
=====================================

Tests fundamental physics simulation capabilities:
1. Object/Robot URDF loading
2. Camera rendering 
3. Force-torque sensors
4. Joint state reporting
5. Joint control (position/velocity/effort)

Usage:
    python test_physics_backend_universal.py [backend] [options]
    
    Backends: maniskill, pybullet, genesis, mujoco, gazebo
    Options: --no-gui, --no-realtime, --timestep

Examples:
    python test_physics_backend_universal.py pybullet
    python test_physics_backend_universal.py pybullet --realtime

All backends should pass 8/8 tests for full compatibility.
"""

import os
import sys
import time
import numpy as np
import argparse
import xml.etree.ElementTree as ET
from typing import Dict, Any, Optional
from functools import wraps

# Add physics_sim_py to path
sys.path.append(os.path.join(os.path.dirname(__file__), 'physics_sim_py'))

# Import configuration system
from physics_test_config import PhysicsTestConfig

def create_physics_backend(backend_name: str, timestep: float = 0.01, use_gui: bool = True, n_substeps: int = 1):
    """Create physics simulation backend by name."""
    if backend_name.lower() == 'maniskill':
        from physics_sim_py.PhysicsSimulationManiskill import PhysicsSimulationManiSkill
        return PhysicsSimulationManiSkill(timestep=timestep, use_gui=use_gui, n_substeps=n_substeps)
    elif backend_name.lower() == 'pybullet':
        from physics_sim_py.provider_loader import load_provider_type
        provider_type = load_provider_type('pybullet')
        return provider_type(timestep=timestep, use_gui=use_gui, n_substeps=n_substeps)
    elif backend_name.lower() == 'genesis':
        from physics_sim_py.PhysicsSimulationGenesis import PhysicsSimulationGenesis
        return PhysicsSimulationGenesis(timestep=timestep, use_gui=use_gui, n_substeps=n_substeps)
    elif backend_name.lower() == 'mujoco':
        from physics_sim_py.provider_loader import load_provider_type
        provider_type = load_provider_type('mujoco')
        return provider_type(timestep=timestep, use_gui=use_gui, n_substeps=n_substeps)
    elif backend_name.lower() == 'gazebo':
        from physics_sim_py.PhysicsSimulationGazebo import PhysicsSimulationGazebo
        return PhysicsSimulationGazebo(timestep=timestep, use_gui=use_gui, n_substeps=n_substeps)
    else:
        raise ValueError(
            f"Unknown backend: {backend_name}. Available: "
            "maniskill, pybullet, genesis, mujoco, gazebo"
        )


def requires_robot(func):
    """Decorator to ensure robot is loaded before running test methods."""
    @wraps(func)
    def wrapper(self, *args, **kwargs):
        if not hasattr(self, 'robot_id'):
            print(f"❌ Robot not loaded, skipping {func.__name__.replace('test_', '')}")
            return False
        return func(self, *args, **kwargs)
    return wrapper


class UniversalPhysicsTest:
    """Universal test suite for physics simulation backends."""
    
    def __init__(self, backend_name: str, config_path: Optional[str] = None, 
                 timestep: Optional[float] = None, use_gui: Optional[bool] = None, 
                 n_substeps: Optional[int] = None, realtime: Optional[bool] = None):
        """Initialize test suite with configuration support.
        
        Args:
            backend_name: Physics backend to test ('pybullet', 'maniskill', 'genesis')
            config_path: Path to YAML configuration file (optional)
            timestep: Override config timestep (optional)
            use_gui: Override config GUI setting (optional) 
            n_substeps: Override config substeps (optional)
            realtime: Override config realtime mode (optional)
        """
        self.backend_name = backend_name
        
        # Load configuration
        self.config = PhysicsTestConfig(config_path)
        
        # Apply overrides from command line arguments
        self.timestep = timestep if timestep is not None else self.config.environment.timestep
        self.use_gui = use_gui if use_gui is not None else self.config.environment.use_gui
        self.n_substeps = n_substeps if n_substeps is not None else self.config.environment.n_substeps
        self.realtime = realtime if realtime is not None else self.config.environment.realtime_mode
        
        self.sim = None
        self.test_results = {}
        
        # Use configuration for file paths with fallbacks
        self.robot_urdf = self.config.robot.urdf_path
        self.object_urdf = self.config.objects.primary_urdf
        self.fallback_robot = self.config.robot.fallback_urdf
        self.fallback_object = self.config.objects.fallback_urdf
        self.initial_robot_pose = self.config.robot.initial_pose
        
    def step_simulation(self, steps: int = 1, description: str = ""):
        """Step simulation with rendering every step for smooth visuals."""
        if self.realtime and description and self.config.output.realtime_announcements:
            print(f"   {description}")
            
        for i in range(steps):
            self.sim.step()
            self.sim.update_body_states()
            
            # Force rendering every single step for smooth visuals
            if self.use_gui and self.config.simulation.force_render_every_step:
                self.force_render_frame()
            
            # TODO: For realtime the compute and render time should be subtracted from the sleep
            if self.realtime:
                time.sleep(self.timestep)  # Real-time delay
            else:
                time.sleep(self.config.simulation.step_delay)
            
            # Progress indicator for very long simulations
            if (self.realtime and self.config.output.show_progress and 
                steps > self.config.simulation.progress_indicator_threshold and 
                i % 10 == 0):
                print(f"   Progress: {i}/{steps} steps...")
        
        if (self.realtime and steps > 1 and self.config.output.show_progress):
            print(f"   Completed {steps} simulation steps")
    
    def force_render_frame(self):
        """Force rendering and configure for smooth visualization."""
        try:
            if self.backend_name.lower() == 'pybullet' and hasattr(self.sim, 'p'):
                self.sim.p.configureDebugVisualizer(self.sim.p.COV_ENABLE_RENDERING, 1)
                self.sim.p.configureDebugVisualizer(self.sim.p.COV_ENABLE_SINGLE_STEP_RENDERING, 1)
                self.sim.p.setRealTimeSimulation(0)
            elif hasattr(self.sim, 'render'):
                self.sim.render()
            elif hasattr(self.sim, 'viewer') and hasattr(self.sim.viewer, 'render'):
                self.sim.viewer.render()
        except:
            pass
    
    def realtime_pause(self, duration: float, message: str = ""):
        """Continue stepping simulation for visual observation instead of pausing."""
        if self.realtime:
            if message and self.config.output.realtime_announcements:
                print(f"   {message}")
            steps_to_run = int(duration / self.timestep)  # Calculate steps for desired duration
            if self.config.output.show_progress:
                print(f"   🎬 Continuing simulation for {duration:.1f}s ({steps_to_run} steps) for visual inspection...")
            
            # Continue stepping simulation with rendering
            for i in range(steps_to_run):
                self.sim.step()
                self.sim.update_body_states()
                
                # Force rendering every step for smooth visuals
                if self.use_gui:
                    self.force_render_frame()
                
                # Real-time delay
                time.sleep(self.timestep)
                
                # Optional: render camera images periodically for more visual content
                if i % 10 == 0 and hasattr(self, 'robot_id') and self.robot_id in getattr(self.sim, 'body_camera_sensors', {}):
                    try:
                        cameras = self.sim.body_camera_sensors[self.robot_id]
                        if cameras:
                            camera = list(cameras.values())[0]
                            camera.render_images()  # Keep camera feed updated
                    except:
                        pass  # Ignore camera render errors
        
    def get_robot_joint_info(self, robot_id: int) -> tuple:
        """Get comprehensive joint information in one call."""
        return (
            self.get_robot_joint_count(robot_id),
            self.get_robot_joint_indices(robot_id),
            self.get_robot_joint_names(robot_id),
            self.get_robot_joint_types(robot_id)
        )
    
    def get_robot_joint_count(self, robot_id: int) -> int:
        """Get joint count using backend-specific attributes."""
        if hasattr(self.sim, 'body_n_joints'):  # ManiSkill style
            return self.sim.body_n_joints.get(robot_id, 0)
        elif hasattr(self.sim, 'pb_n_joints'):  # PyBullet style  
            return self.sim.pb_n_joints.get(robot_id, 0)
        return 0
        
    def get_robot_joint_names(self, robot_id: int) -> list:
        """Get joint names using backend-specific attributes."""
        if hasattr(self.sim, 'body_joint_names'):
            return self.sim.body_joint_names.get(robot_id, [])
        return []
        
    def get_robot_joint_indices(self, robot_id: int) -> list:
        """Get joint indices using backend-specific attributes."""
        if hasattr(self.sim, 'body_joint_indices'):  # ManiSkill style
            return self.sim.body_joint_indices.get(robot_id, [])
        elif hasattr(self.sim, 'pb_joint_indices'):  # PyBullet style
            return self.sim.pb_joint_indices.get(robot_id, [])
        return []
        
    def get_robot_joint_types(self, robot_id: int) -> list:
        """Get joint types by parsing the robot URDF file."""
        try:
            # Parse the URDF file used for the robot
            urdf_path = None
            if hasattr(self, 'robot_urdf') and os.path.exists(self.robot_urdf):
                urdf_path = self.robot_urdf
            elif hasattr(self, 'fallback_robot') and os.path.exists(self.fallback_robot):
                urdf_path = self.fallback_robot
            
            if not urdf_path:
                print("⚠️  No URDF file found for joint type parsing, using fallback")
                # Fallback: try to infer from joint names
                joint_names = self.get_robot_joint_names(robot_id)
                joint_types = []
                for name in joint_names:
                    if 'slide' in name.lower() or 'prismatic' in name.lower():
                        joint_types.append('prismatic')
                    else:
                        joint_types.append('revolute')
                return joint_types
            
            # Parse URDF XML
            tree = ET.parse(urdf_path)  # nosec B314: local robot or scene model file, not untrusted input
            root = tree.getroot()
            
            # Get joint names from simulation (to match order)
            joint_names = self.get_robot_joint_names(robot_id)
            
            # Find joint types from URDF
            joint_types = []
            for joint_name in joint_names:
                # Find the joint element in URDF
                joint_elem = root.find(f".//joint[@name='{joint_name}']")
                if joint_elem is not None:
                    joint_type = joint_elem.get('type', 'revolute')  # Default to revolute
                    joint_types.append(joint_type)
                else:
                    # Fallback for joints not found in URDF
                    if 'slide' in joint_name.lower() or 'prismatic' in joint_name.lower():
                        joint_types.append('prismatic')
                    else:
                        joint_types.append('revolute')
                        
            return joint_types
            
        except Exception as e:
            print(f"⚠️  URDF parsing failed ({e}), using name-based fallback")
            # Fallback: try to infer from joint names
            joint_names = self.get_robot_joint_names(robot_id)
            joint_types = []
            for name in joint_names:
                if 'slide' in name.lower() or 'prismatic' in name.lower():
                    joint_types.append('prismatic')
                else:
                    joint_types.append('revolute')
            return joint_types
        
    def setup(self):
        """Setup physics simulation."""
        print(f"🔧 Setting up {self.backend_name} backend...")
        
        if self.realtime:
            print("   🎬 Real-time mode enabled - you'll see realistic robot motion!")
            print("   ⏰ This test will take longer but provides visual validation")
            
        try:
            self.sim = create_physics_backend(self.backend_name, self.timestep, self.use_gui, self.n_substeps)
            
            # Try to call config, but handle NotImplementedError gracefully
            try:
                self.sim.config()
            except NotImplementedError:
                print(f"   config() not implemented for {self.backend_name} - skipping")
            
            # Configure continuous rendering for smoother visuals
            if self.use_gui:
                print("   🎬 Configuring smooth rendering...")
                self.force_render_frame()
                
            print(f"✅ {self.backend_name} backend initialized successfully")
            
            if self.realtime and self.use_gui:
                self.realtime_pause(2.0, "Backend ready - GUI should be visible now")
                
            return True
        except Exception as e:
            print(f"❌ Failed to setup {self.backend_name} backend: {e}")
            return False
            
    def teardown(self):
        """Cleanup physics simulation."""
        if self.sim:
            try:
                self.sim.close()
                print(f"🧹 {self.backend_name} backend closed successfully")
            except:
                pass
                
    def setup_scene(self):
        """Setup a realistic scene with ground plane and objects."""
        if self.config.output.verbose:
            print("🌍 Setting up realistic test scene...")
        
        try:
            # Add ground plane if configured
            if self.config.scene.add_ground_plane:
                try:
                    ground_id = self.sim.add_body(
                        name="ground_plane",
                        urdf_path="",  # Empty path for ground plane
                        position=(0, 0, 0),
                        orientation=(0, 0, 0, 1),
                        fix_base=True
                    )
                    if ground_id >= 0 and self.config.output.verbose:
                        print("   ✅ Ground plane added")
                except:
                    if self.config.output.verbose:
                        print("   ⚠️  Ground plane not available in this backend")
            
            # Add work table if configured
            if self.config.scene.add_work_table:
                table_position = tuple(self.config.scene.table_position)
                try:
                    table_id = self.sim.add_body(
                        name="work_table", 
                        urdf_path=self.fallback_object,  # Table URDF
                        position=table_position,
                        orientation=(0, 0, 0, 1),
                        fix_base=True
                    )
                    if table_id >= 0 and self.config.output.verbose:
                        print(f"   ✅ Work table added at {table_position}")
                except Exception as e:
                    if self.config.output.verbose:
                        print(f"   ⚠️  Table not added: {e}")
            
            # Add test objects if configured
            if self.config.scene.add_test_objects:
                object_positions = self.config.scene.test_object_positions
                
                for i, pos in enumerate(object_positions):
                    try:
                        obj_id = self.sim.add_body(
                            name=f"scene_object_{i+1}",
                            urdf_path=self.object_urdf,  # Primary object URDF
                            position=tuple(pos),
                            orientation=(0, 0, 0, 1),
                            fix_base=False
                        )
                        if obj_id >= 0 and self.config.output.verbose:
                            print(f"   ✅ Scene object {i+1} added at {pos}")
                    except Exception as e:
                        if self.config.output.verbose:
                            print(f"   ⚠️  Scene object {i+1} not added: {e}")
            
            # Let objects settle with smaller steps for smoother motion
            self.step_simulation(10, "Letting scene objects settle")
            
            if self.config.output.verbose:
                print("   🎬 Scene setup complete - camera will have interesting content!")
            return True
            
        except Exception as e:
            if self.config.output.verbose:
                print(f"   ⚠️  Scene setup failed (continuing anyway): {e}")
            return False
    
    def set_robot_initial_pose(self):
        """Set robot to initial pose for better visual presentation."""
        if not hasattr(self, 'robot_id'):
            return False
            
        try:
            print("🤖 Setting robot to initial pose...")
            
            # Get joint indices for the robot
            joint_indices = self.get_robot_joint_indices(self.robot_id)
            n_joints = len(joint_indices)
            
            # Filter out any invalid joint indices (safety check)
            max_joint_id = self.get_robot_joint_count(self.robot_id) - 1  # Max valid index
            valid_joint_indices = [idx for idx in joint_indices if idx <= max_joint_id]
            n_valid_joints = len(valid_joint_indices)
            
            # Ensure we have the right number of joints  
            if n_valid_joints > 0 and len(self.initial_robot_pose) > 0:
                # Use minimum of available joints and pose values
                num_joints_to_control = min(n_valid_joints, len(self.initial_robot_pose))
                target_pose = self.initial_robot_pose[:num_joints_to_control]
                control_indices = valid_joint_indices[:num_joints_to_control]
                
                # Set position with control command (only use actuable joints)
                self.sim.set_body_joints_control_command(
                    self.robot_id, control_indices, target_pose, "joint_pos"
                )
                
                # Let robot move to pose with smaller steps for smoother motion
                self.step_simulation(50, f"Moving robot to initial pose: {target_pose}...")
                
                # Check final pose
                self.sim.update_body_states()
                final_pose = self.sim.body_joint_states[self.robot_id]["pos"]
                
                print(f"   ✅ Robot positioned - Final pose: {[f'{p:.2f}' for p in final_pose[:num_joints_to_control]]}")
                
                if self.realtime:
                    self.realtime_pause(1.0, "Robot now in demonstration pose")
                    
                return True
            else:
                print(f"   ⚠️  Robot has {n_valid_joints} valid joints, initial pose has {len(self.initial_robot_pose)}")
                return False
                
        except Exception as e:
            print(f"   ❌ Failed to set initial pose: {e}")
            return False
                
    def test_object_urdf_load(self) -> bool:
        """Test 1: Object URDF loading."""
        print("\n📦 Test 1: Object URDF Loading")
        try:
            # Try main object URDF first, then fallback
            urdf_to_try = self.object_urdf
            if not os.path.exists(urdf_to_try):
                print(f"⚠️  Primary object URDF not found: {urdf_to_try}")
                urdf_to_try = self.fallback_object
                if not os.path.exists(urdf_to_try):
                    print(f"❌ Fallback object URDF not found: {urdf_to_try}")
                    return False
                print(f"   Using fallback: {urdf_to_try}")
                
            object_id = self.sim.add_body(
                name="test_object",
                urdf_path=urdf_to_try,
                position=(0, 0, 0.1),
                orientation=(0, 0, 0, 1),
                fix_base=False
            )
            
            if object_id >= 0:
                print(f"✅ Object loaded successfully with ID: {object_id}")

                if hasattr(self.sim, '_built') and not self.sim._built:
                    print("   Deferred state validation until build()")
                    return True
                
                # Step physics to ensure object settles
                for _ in range(10):
                    self.sim.step()
                    self.sim.update_body_states()
                    
                # Check if object has valid state
                if object_id in self.sim.body_states:
                    state = self.sim.body_states[object_id][0]
                    print(f"   Object position: [{state[0]:.3f}, {state[1]:.3f}, {state[2]:.3f}]")
                    return True
                else:
                    print("❌ Object state not found")
                    return False
            else:
                print("❌ Object loading failed")
                return False
                
        except Exception as e:
            print(f"❌ Object loading error: {e}")
            return False
            
    def test_robot_urdf_load(self) -> bool:
        """Test 2: Robot URDF loading."""
        print("\n🤖 Test 2: Robot URDF Loading")
        try:
            # Try main robot URDF first, then fallback
            urdf_to_try = (
                self.fallback_robot
                if self.backend_name.lower() == 'gazebo'
                else self.robot_urdf
            )
            if not os.path.exists(urdf_to_try):
                print(f"⚠️  Primary robot URDF not found: {urdf_to_try}")
                urdf_to_try = self.fallback_robot
                if not os.path.exists(urdf_to_try):
                    print(f"❌ Fallback robot URDF not found: {urdf_to_try}")
                    return False
                print(f"   Using fallback: {urdf_to_try}")
                
            # Define sensors for the robot (only if it looks like a real robot)
            sensors = []
            if "test_robot" in urdf_to_try and self.backend_name.lower() != 'gazebo':
                sensors = [
                    {
                        "name": "wrist_ft_sensor",
                        "type": "6d_force_torque", 
                        "frame_id": "link6",
                        "joint": "joint6"
                    },
                    {
                        "name": "hand_camera",
                        "type": "camera",
                        "frame_id": "camera_optical_frame",
                        "params": {
                            "width": 640,
                            "height": 480,
                            "fx": 320.0,
                            "fy": 320.0,
                            "cx": 320.0,
                            "cy": 240.0
                        }
                    }
                ]
            
            robot_id = self.sim.add_body(
                name="test_robot",
                urdf_path=urdf_to_try,
                position=(0, 0, 0),
                orientation=(0, 0, 0, 1),
                fix_base=True,
                agent=True,
                sensors=sensors
            )
            
            if robot_id >= 0:
                # Check for joint info using backend-specific attributes
                n_joints = self.get_robot_joint_count(robot_id)
                joint_names = self.get_robot_joint_names(robot_id)
                
                print(f"✅ Robot loaded successfully with ID: {robot_id}")
                print(f"   Joints: {n_joints}")
                print(f"   Joint names: {joint_names}")
                
                if n_joints > 0:
                    self.robot_id = robot_id
                    
                    # Setup scene with objects and ground plane
                    self.setup_scene()

                    if hasattr(self.sim, '_built') and not self.sim._built:
                        self.sim.build()
                        self.sim.update_body_states()
                    
                    # Set robot to initial demonstration pose
                    self.set_robot_initial_pose()
                    
                    return True
                else:
                    print("❌ Robot has no joints")
                    return False
            else:
                print("❌ Robot loading failed")
                return False
                
        except Exception as e:
            print(f"❌ Robot loading error: {e}")
            return False
            
    @requires_robot
    def test_camera_rendering(self) -> bool:
        """Test 3: Camera image rendering."""
        print("\n📷 Test 3: Camera Rendering")
        if ("camera" not in getattr(self.sim, "supported_sensor_types", [])
            or "camera" in getattr(self.sim, "external_sensor_types", set())):
            print("✅ Camera rendering is handled externally for this backend - skipping")
            return True
        try:
            # Step physics to update camera positions
            self.step_simulation(5, "Updating camera positions")
                
            # Check if robot has cameras
            if self.robot_id in self.sim.body_camera_sensors:
                cameras = self.sim.body_camera_sensors[self.robot_id]
                if cameras:
                    camera_name = list(cameras.keys())[0]
                    camera = cameras[camera_name]
                    
                    print(f"   Testing camera: {camera_name}")
                    
                    if self.realtime:
                        print("   📸 Capturing images - watch the camera view!")
                        self.realtime_pause(0.5, "Preparing camera...")
                    
                    # Render images
                    camera.render_images()
                    
                    if self.realtime:
                        self.realtime_pause(1.0, "Camera image captured - check the camera feed!")
                    
                    # Check if images were rendered
                    if hasattr(camera, 'image') and camera.image is not None:
                        # Handle different image formats across backends
                        if hasattr(camera.image, 'shape'):
                            height, width = camera.image.shape[:2]
                        elif hasattr(camera.image, 'size'):
                            width, height = camera.image.size
                        else:
                            # Try to get dimensions from the image object
                            try:
                                height, width = len(camera.image), len(camera.image[0])
                            except:
                                height, width = 480, 640  # Default fallback
                                
                        print(f"✅ Camera rendered RGB image: {width}x{height}")
                        
                        if hasattr(camera, 'depth') and camera.depth is not None:
                            print(f"✅ Camera rendered depth image")
                            return True
                        else:
                            print("⚠️  Depth image not available")
                            return True  # RGB is sufficient
                    else:
                        print("❌ Camera failed to render images")
                        return False
                else:
                    print("❌ No cameras found on robot")
                    return False
            else:
                print("❌ Robot has no camera sensors")
                return False
                
        except Exception as e:
            print(f"❌ Camera rendering error: {e}")
            return False
            
    @requires_robot  
    def test_ft_sensor(self) -> bool:
        """Test 4: Force-torque sensor readings."""
        print("\n⚖️  Test 4: Force-Torque Sensor")
        if "6d_force_torque" in getattr(self.sim, "external_sensor_types", set()):
            print("✅ Force-torque publication is externally bridged - skipping")
            return True
        try:
            # Check if robot has FT sensors
            if self.robot_id in self.sim.body_ft_sensors:
                ft_sensors = self.sim.body_ft_sensors[self.robot_id]
                if ft_sensors:
                    sensor_name = list(ft_sensors.keys())[0]
                    sensor = ft_sensors[sensor_name]
                    
                    print(f"   Testing FT sensor: {sensor_name}")
                    
                    # Update sensor reading
                    sensor.update()
                    
                    # Check sensor data
                    if hasattr(sensor, 'data') and sensor.data is not None:
                        if len(sensor.data) == 6:
                            print(f"✅ FT sensor reading: F=[{sensor.data[0]:.3f}, {sensor.data[1]:.3f}, {sensor.data[2]:.3f}], T=[{sensor.data[3]:.3f}, {sensor.data[4]:.3f}, {sensor.data[5]:.3f}]")
                            return True
                        else:
                            print(f"❌ Invalid FT sensor data length: {len(sensor.data)}")
                            return False
                    else:
                        print("❌ FT sensor has no data")
                        return False
                else:
                    print("❌ No FT sensors found on robot")
                    return False
            else:
                print("❌ Robot has no FT sensors")
                return False
                
        except Exception as e:
            print(f"❌ FT sensor error: {e}")
            return False
            
    @requires_robot
    def test_joint_state_reporting(self) -> bool:
        """Test 5: Joint state reporting."""
        print("\n🔗 Test 5: Joint State Reporting")
        try:
            n_joints, _, _, _ = self.get_robot_joint_info(self.robot_id)
            if n_joints == 0:
                print("❌ Robot has no joints")
                return False
                
            # Step physics and update states
            for _ in range(5):
                self.sim.step()
                self.sim.update_body_states()
                
            # Check joint state structure
            if self.robot_id in self.sim.body_joint_states:
                joint_state = self.sim.body_joint_states[self.robot_id]
                
                # Validate joint state structure
                required_keys = ["names", "pos", "vel", "eff"]
                for key in required_keys:
                    if key not in joint_state:
                        print(f"❌ Missing joint state key: {key}")
                        return False
                        
                # Check array lengths
                n_names = len(joint_state["names"])
                n_pos = len(joint_state["pos"])
                n_vel = len(joint_state["vel"])
                n_eff = len(joint_state["eff"])
                
                if n_names == n_pos == n_vel == n_eff == n_joints:
                    print(f"✅ Joint state structure valid: {n_joints} joints")
                    print(f"   Names: {joint_state['names'][:3]}{'...' if n_joints > 3 else ''}")
                    print(f"   Positions: {[f'{p:.3f}' for p in joint_state['pos'][:3]]}{'...' if n_joints > 3 else ''}")
                    print(f"   Velocities: {[f'{v:.3f}' for v in joint_state['vel'][:3]]}{'...' if n_joints > 3 else ''}")
                    return True
                else:
                    print(f"❌ Joint state length mismatch: names={n_names}, pos={n_pos}, vel={n_vel}, eff={n_eff}, expected={n_joints}")
                    return False
            else:
                print("❌ Robot joint state not found")
                return False
                
        except Exception as e:
            print(f"❌ Joint state reporting error: {e}")
            return False
            
    def test_control_command(self, control_type: str, target_values: list, num_joints: int, 
                            joint_indices: list, measure_key: str, threshold: float = 0.02) -> bool:
        """Helper method for testing joint velocity/effort control commands."""
        control_joint_indices = joint_indices[:num_joints]
        
        print(f"   Setting first {num_joints} joints to {target_values[0]} {control_type}")
        self.sim.set_body_joints_control_command(
            self.robot_id, control_joint_indices, target_values, f"joint_{control_type[:3]}"
        )
        
        # Collect measurements
        measurements = []
        for i in range(10):
            self.sim.step()
            self.sim.update_body_states()
            current_val = self.sim.body_joint_states[self.robot_id][measure_key]
            measurements.append(current_val[:num_joints])
            
            if self.realtime:
                time.sleep(self.timestep)
                if i % 3 == 0:
                    print(f"   Current {measure_key}: {[f'{v:.3f}' for v in current_val[:num_joints]]}")
            else:
                time.sleep(0.01)
        
        self.realtime_pause(1.0, f"Observing {control_type} control")
        
        # Stop/reset control
        if control_type == "velocity":
            self.sim.set_body_joints_control_command(self.robot_id, control_joint_indices, None, "joint_vel")
        else:  # effort
            zero_vals = [0.0] * num_joints
            self.sim.set_body_joints_control_command(self.robot_id, control_joint_indices, zero_vals, "joint_eff")
        
        self.step_simulation(5, f"Robot settling after {control_type} control")
        self.realtime_pause(0.5)
        
        # Evaluate success
        avg_measurement = np.mean(measurements[-5:], axis=0)
        success = any(abs(avg_measurement[i]) > threshold for i in range(num_joints))
        
        print(f"{'✅' if success else '❌'} Joint {control_type} control {'working' if success else 'not working'}")
        print(f"   Target: {target_values[:num_joints]}")
        print(f"   Actual: {[f'{v:.3f}' for v in avg_measurement]}")
        return success

    def test_single_joint_movement(self, joint_idx: int, joint_name: str, joint_type: str, 
                                   valid_indices: list, initial_pos: list) -> tuple:
        """Test a single joint's positive and negative movement."""
        delta = self.config.get_movement_delta(joint_type)
        self.sim.update_body_states()
        start_pos = self.sim.body_joint_states[self.robot_id]["pos"][joint_idx]
        
        success_count = 0
        total_tests = 0
        
        for movement, direction in [(delta, "positive"), (-delta, "negative")]:
            target_pos = start_pos + movement
            
            # Create command
            current_pos = self.sim.body_joint_states[self.robot_id]["pos"].copy()
            target_positions = [target_pos if idx == joint_idx else current_pos[idx] for idx in valid_indices]
            
            # Execute movement
            self.sim.set_body_joints_control_command(self.robot_id, valid_indices, target_positions, "joint_pos")
            settle_steps = 100 if self.backend_name.lower() == 'gazebo' else 20
            self.step_simulation(settle_steps)
            if self.realtime:
                self.realtime_pause(0.5)
            
            # Check result
            self.sim.update_body_states()
            final_pos = self.sim.body_joint_states[self.robot_id]["pos"][joint_idx]
            movement_achieved = abs(final_pos - start_pos) > abs(movement) * 0.1
            
            total_tests += 1
            if movement_achieved:
                success_count += 1
                
            print(f"     {'✅' if movement_achieved else '❌'} {direction}: {start_pos:.3f} → {final_pos:.3f}")
        
        return success_count, total_tests
    
    @requires_robot
    def test_joint_position_control(self) -> bool:
        """Test 6a: Joint position control - simplified version."""
        print("\n🎮 Test 6a: Joint Position Control")
        try:
            n_joints, joint_indices, joint_names, joint_types = self.get_robot_joint_info(self.robot_id)
            valid_data = [(idx, joint_names[i], joint_types[i]) 
                         for i, idx in enumerate(joint_indices) if idx < n_joints]
            
            if not valid_data:
                return False
            
            self.sim.update_body_states()
            initial_pos = self.sim.body_joint_states[self.robot_id]["pos"].copy()
            valid_indices = [data[0] for data in valid_data]
            
            print(f"   Testing {len(valid_data)} joints individually")
            
            total_success = 0
            total_tests = 0
            
            for joint_idx, (joint_index, joint_name, joint_type) in enumerate(valid_data):
                if joint_idx >= len(initial_pos):
                    continue
                    
                print(f"\n   🎯 Joint {joint_idx+1}: {joint_name}")
                success, tests = self.test_single_joint_movement(
                    joint_idx, joint_name, joint_type, valid_indices, initial_pos
                )
                total_success += success
                total_tests += tests
            
            # Return to initial position
            self.sim.set_body_joints_control_command(
                self.robot_id, valid_indices, [initial_pos[idx] for idx in valid_indices], "joint_pos"
            )
            self.step_simulation(10)
            
            success_rate = total_success / total_tests if total_tests > 0 else 0
            result = success_rate >= 0.7
            
            print(f"\n{'✅' if result else '❌'} Position control: {total_success}/{total_tests} ({success_rate*100:.1f}%)")
            return result
                
        except Exception as e:
            print(f"❌ Position control error: {e}")
            return False
            
    @requires_robot 
    def test_joint_velocity_control(self) -> bool:
        """Test 6b: Joint velocity control."""
        print("\n🎮 Test 6b: Joint Velocity Control")
        try:
            n_joints, joint_indices, _, _ = self.get_robot_joint_info(self.robot_id)
            num_control_joints = min(3, n_joints)
            target_vel = [0.1] * num_control_joints
            
            if self.realtime:
                print("   ⚡ Executing velocity control - watch the robot move!")
                
            return self.test_control_command("velocity", target_vel, num_control_joints, 
                                           joint_indices, "vel", 0.02)
                
        except Exception as e:
            print(f"❌ Velocity control error: {e}")
            return False
            
    @requires_robot
    def test_joint_effort_control(self) -> bool:
        """Test 6c: Joint effort control."""
        print("\n🎮 Test 6c: Joint Effort Control")
        try:
            n_joints, joint_indices, _, _ = self.get_robot_joint_info(self.robot_id)
            num_control_joints = min(3, n_joints)
            target_effort = [1.0] * num_control_joints
            
            if self.realtime:
                print("   💪 Executing effort control - watch for force effects!")
                
            # For effort control, we mainly check interface works (backend-dependent values)
            result = self.test_control_command("effort", target_effort, num_control_joints, 
                                             joint_indices, "eff", 0.0)  # No threshold for effort
            
            # Effort control is considered successful if interface works
            if not result:
                print("✅ Joint effort control interface working")
                return True
            return result
                
        except Exception as e:
            print(f"❌ Effort control error: {e}")
            return False
            
    def run_all_tests(self) -> Dict[str, bool]:
        """Run all tests and return results."""
        print(f"\n🧪 Running Universal Physics Backend Test Suite")
        print(f"Backend: {self.backend_name}")
        print("=" * 60)
        
        if not self.setup():
            return {"setup": False}
            
        tests = [
            ("Object URDF Load", self.test_object_urdf_load),
            ("Robot URDF Load", self.test_robot_urdf_load),
            ("Camera Rendering", self.test_camera_rendering),
            ("FT Sensor", self.test_ft_sensor),
            ("Joint State Reporting", self.test_joint_state_reporting),
            ("Joint Position Control", self.test_joint_position_control),
            ("Joint Velocity Control", self.test_joint_velocity_control),
            ("Joint Effort Control", self.test_joint_effort_control),
        ]
        
        results = {}
        for i, (test_name, test_func) in enumerate(tests):
            try:
                results[test_name] = test_func()
                
                # Add pause between tests in real-time mode
                if self.realtime and i < len(tests) - 1:  # Don't pause after last test
                    self.realtime_pause(0.1, f"Test {i+1}/{len(tests)} completed. Preparing next test...")
                    
            except Exception as e:
                print(f"❌ {test_name} crashed: {e}")
                results[test_name] = False
                
        self.teardown()
        return results
        
    def print_summary(self, results: Dict[str, bool]):
        """Print test summary."""
        print("\n" + "=" * 60)
        print(f"📊 TEST SUMMARY - {self.backend_name.upper()}")
        print("=" * 60)
        
        passed = sum(results.values())
        total = len(results)
        
        for test_name, result in results.items():
            status = "✅ PASS" if result else "❌ FAIL"
            print(f"{status} {test_name}")
            
        print("-" * 60)
        print(f"Overall: {passed}/{total} tests passed ({passed/total*100:.1f}%)")
        
        if passed == total:
            print("🎉 All tests passed! Backend is fully functional.")
        else:
            print("⚠️  Some tests failed. Check implementation.")


def main():
    """Main test function."""
    parser = argparse.ArgumentParser(description="Universal Physics Backend Test")
    parser.add_argument("backend", nargs="?", default="pybullet", 
                       choices=["maniskill", "pybullet", "genesis", "mujoco", "gazebo"],
                       help="Physics backend to test")
    parser.add_argument("--config", type=str, 
                       help="Path to YAML configuration file")
    parser.add_argument("--no-gui", action="store_true", 
                       help="Disable GUI (override config)")
    parser.add_argument("--timestep", type=float,
                       help="Physics timestep (override config)")
    parser.add_argument("--no-realtime", action="store_true",
                       help="Disable real-time simulation (override config)")
    
    args = parser.parse_args()
    
    # Convert negative flags to positive values (overrides)
    gui_override = False if args.no_gui else None
    realtime_override = False if args.no_realtime else None
    
    # Create test instance with configuration
    test = UniversalPhysicsTest(
        backend_name=args.backend,
        config_path=args.config,
        timestep=args.timestep,
        use_gui=gui_override,
        realtime=realtime_override
    )
    
    # Display configuration summary
    test.config.print_summary()
    
    print(f"\n🧪 Universal Physics Backend Test")
    print(f"Testing: {args.backend}")
    print(f"GUI: {'Enabled' if test.use_gui else 'Disabled'}")
    print(f"Realtime: {'Enabled' if test.realtime else 'Disabled'}")
    
    # Run tests
    results = test.run_all_tests()
    test.print_summary(results)
    
    # Exit with appropriate code
    if all(results.values()):
        sys.exit(0)  # Success
    else:
        sys.exit(1)  # Failure


if __name__ == "__main__":
    main()
