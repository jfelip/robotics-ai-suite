#!/usr/bin/env python3
# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""
Physics Test Configuration Manager
=================================

Manages YAML-based configuration for physics backend testing.
Provides type-safe access to configuration parameters with defaults.
"""

import os
from pathlib import Path
import yaml
from typing import Dict, Any, List, Optional
from dataclasses import dataclass


@dataclass
class EnvironmentConfig:
    timestep: float = 0.01
    n_substeps: int = 1
    realtime_factor: float = 1.0
    use_gui: bool = False
    realtime_mode: bool = False


@dataclass
class RobotConfig:
    urdf_path: str = "urdf/test_robot_with_gripper.urdf"
    fallback_urdf: str = "urdf/test_robot.urdf"
    initial_pose: List[float] = None
    
    def __post_init__(self):
        if self.initial_pose is None:
            self.initial_pose = [0, 0.5, -1.7, 0, -1.7, 0, 0, 0, 0]


@dataclass
class ObjectsConfig:
    primary_urdf: str = "urdf/test_object.urdf"
    fallback_urdf: str = "urdf/test_object.urdf"


@dataclass
class SceneConfig:
    add_ground_plane: bool = True
    add_work_table: bool = True
    table_position: List[float] = None
    add_test_objects: bool = True
    test_object_positions: List[List[float]] = None
    
    def __post_init__(self):
        if self.table_position is None:
            self.table_position = [-0.6, 0, -0.8]
        if self.test_object_positions is None:
            self.test_object_positions = [[-0.5, -0.1, 0.8], [-0.7, 0.1, 0.8], [-0.6, 0.0, 0.8]]


@dataclass
class TestConfig:
    enabled: bool = True


@dataclass
class CameraTestConfig(TestConfig):
    capture_delay: float = 0.5
    observation_time: float = 1.0


@dataclass
class FTSensorTestConfig(TestConfig):
    settle_time: float = 0.5


@dataclass
class JointStatesTestConfig(TestConfig):
    update_steps: int = 5


@dataclass
class PositionControlTestConfig(TestConfig):
    test_individual_joints: bool = True
    movement_deltas: Dict[str, float] = None
    movement_threshold: float = 0.1
    settle_steps: int = 15
    observation_time: float = 1.0
    return_to_initial: bool = True
    success_threshold: float = 0.7
    
    def __post_init__(self):
        defaults = {
            'revolute': 0.3,
            'continuous': 0.3,
            'prismatic': 0.05,
            'default': 0.1
        }
        defaults.update(self.movement_deltas or {})
        self.movement_deltas = defaults


@dataclass
class VelocityControlTestConfig(TestConfig):
    target_velocity: float = 0.1
    num_test_joints: int = 3
    test_duration_steps: int = 10
    settle_steps: int = 5
    velocity_threshold: float = 0.02
    observation_time: float = 1.0


@dataclass
class EffortControlTestConfig(TestConfig):
    target_effort: float = 1.0
    num_test_joints: int = 3
    test_duration_steps: int = 10
    settle_steps: int = 5
    observation_time: float = 1.0


@dataclass
class SimulationConfig:
    step_delay: float = 0.01
    progress_indicator_threshold: int = 10
    force_render_every_step: bool = True


@dataclass
class OutputConfig:
    verbose: bool = True
    show_joint_details: bool = True
    show_progress: bool = True
    success_emoji: bool = True
    realtime_announcements: bool = True


class PhysicsTestConfig:
    """Main configuration class for physics testing framework."""
    
    def __init__(self, config_path: Optional[str] = None):
        """Initialize configuration from YAML file or defaults."""
        self.config_path = config_path or self._get_default_config_path()
        self._load_config()
        
    def _get_default_config_path(self) -> str:
        """Get default configuration file path."""
        script_dir = os.path.dirname(os.path.abspath(__file__))
        return os.path.join(script_dir, 'test_config.yaml')
        
    def _load_config(self):
        """Load configuration from YAML file."""
        try:
            with open(self.config_path, 'r') as file:
                config_data = yaml.safe_load(file)
        except FileNotFoundError:
            print(f"⚠️  Config file not found: {self.config_path}")
            print("Using default configuration...")
            config_data = {}
        except yaml.YAMLError as e:
            print(f"❌ Error parsing config file: {e}")
            print("Using default configuration...")
            config_data = {}
            
        # Initialize configuration objects with data from YAML
        self.environment = EnvironmentConfig(**config_data.get('environment', {}))
        self.robot = RobotConfig(**config_data.get('robot', {}))
        self.objects = ObjectsConfig(**config_data.get('objects', {}))
        package_root = Path(__file__).resolve().parents[1]
        for config, attributes in (
            (self.robot, ('urdf_path', 'fallback_urdf')),
            (self.objects, ('primary_urdf', 'fallback_urdf')),
        ):
            for attribute in attributes:
                value = Path(getattr(config, attribute))
                if not value.is_absolute():
                    setattr(config, attribute, str(package_root / value))
        self.scene = SceneConfig(**config_data.get('scene', {}))
        self.simulation = SimulationConfig(**config_data.get('simulation', {}))
        self.output = OutputConfig(**config_data.get('output', {}))
        
        # Test configurations
        tests_data = config_data.get('tests', {})
        self.camera = CameraTestConfig(**tests_data.get('camera', {}))
        self.ft_sensor = FTSensorTestConfig(**tests_data.get('ft_sensor', {}))
        self.joint_states = JointStatesTestConfig(**tests_data.get('joint_states', {}))
        self.position_control = PositionControlTestConfig(**tests_data.get('position_control', {}))
        self.velocity_control = VelocityControlTestConfig(**tests_data.get('velocity_control', {}))
        self.effort_control = EffortControlTestConfig(**tests_data.get('effort_control', {}))
        
        # Backend-specific configurations
        self.backends = config_data.get('backends', {})
        
    def get_movement_delta(self, joint_type: str) -> float:
        """Get movement delta for specific joint type."""
        joint_type_lower = joint_type.lower()
        return self.position_control.movement_deltas.get(
            joint_type_lower, 
            self.position_control.movement_deltas['default']
        )
        
    def is_test_enabled(self, test_name: str) -> bool:
        """Check if a specific test is enabled."""
        test_configs = {
            'camera': self.camera,
            'ft_sensor': self.ft_sensor, 
            'joint_states': self.joint_states,
            'position_control': self.position_control,
            'velocity_control': self.velocity_control,
            'effort_control': self.effort_control
        }
        return test_configs.get(test_name, TestConfig()).enabled
        
    def get_backend_config(self, backend_name: str) -> Dict[str, Any]:
        """Get backend-specific configuration."""
        return self.backends.get(backend_name, {}).get('additional_config', {})
        
    def print_summary(self):
        """Print configuration summary."""
        print("\n📋 Test Configuration Summary")
        print("=" * 50)
        print(f"Environment: timestep={self.environment.timestep}, GUI={self.environment.use_gui}")
        print(f"Robot URDF: {os.path.basename(self.robot.urdf_path)}")
        print(f"Scene: table={self.scene.add_work_table}, objects={len(self.scene.test_object_positions)}")
        
        enabled_tests = [name for name in ['camera', 'ft_sensor', 'joint_states', 
                        'position_control', 'velocity_control', 'effort_control'] 
                        if self.is_test_enabled(name)]
        print(f"Enabled tests: {', '.join(enabled_tests)}")
        print("=" * 50)


def load_config(config_path: Optional[str] = None) -> PhysicsTestConfig:
    """Convenience function to load configuration."""
    return PhysicsTestConfig(config_path)


if __name__ == "__main__":
    # Test configuration loading
    config = load_config()
    config.print_summary()
    
    # Test specific configurations
    print(f"\n🔧 Position control movement deltas:")
    for joint_type in ['revolute', 'prismatic', 'unknown']:
        delta = config.get_movement_delta(joint_type)
        print(f"  {joint_type}: {delta}")
        
    print(f"\n✅ Camera test enabled: {config.is_test_enabled('camera')}")
    print(f"✅ Velocity control enabled: {config.is_test_enabled('velocity_control')}")
