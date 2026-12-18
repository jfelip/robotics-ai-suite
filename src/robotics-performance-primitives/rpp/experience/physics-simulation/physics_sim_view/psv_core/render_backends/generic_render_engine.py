# Copyright (c) 2025 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""
Abstract base classes for render engine backends.

This module defines the interface that all render backends must implement,
following the same abstraction pattern used in physics_sim for physics engines.
"""

from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from enum import Enum, auto
from typing import Dict, List, Optional, Tuple, Any
import numpy as np


class RenderMode(Enum):
    """Render mode for the engine."""
    OFFSCREEN = auto()  # Headless rendering (e.g., pyrender with EGL/OSMesa)
    INTERACTIVE = auto()  # Interactive viewer (e.g., viser web UI)
    HYBRID = auto()  # Both offscreen and interactive


@dataclass
class RenderEngineCapabilities:
    """Describes the capabilities of a render backend."""
    supports_offscreen: bool = False
    supports_interactive: bool = False
    supports_shadows: bool = False
    supports_semantic_segmentation: bool = False
    supports_instance_segmentation: bool = False
    supports_depth: bool = True
    supports_normals: bool = False
    max_texture_size: int = 4096
    headless_backend: Optional[str] = None  # 'egl', 'osmesa', None


@dataclass
class CameraIntrinsics:
    """Camera intrinsic parameters."""
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    near: float = 0.01
    far: float = 100.0
    
    def to_matrix(self) -> np.ndarray:
        """Return 3x3 camera intrinsic matrix K."""
        return np.array([
            [self.fx, 0, self.cx],
            [0, self.fy, self.cy],
            [0, 0, 1]
        ])


@dataclass
class RenderCamera:
    """
    Represents a camera in the render engine.
    
    Similar to GenericSimulatedCamera in physics_sim, but focused on rendering.
    """
    name: str
    frame_id: str
    intrinsics: CameraIntrinsics
    pose: np.ndarray = field(default_factory=lambda: np.eye(4))  # 4x4 world pose
    
    # Cached rendered images
    color_image: Optional[np.ndarray] = None
    depth_image: Optional[np.ndarray] = None
    semantic_image: Optional[np.ndarray] = None
    
    def get_pose_xyzquat(self) -> List[float]:
        """Return pose as [x, y, z, qx, qy, qz, qw]."""
        from scipy.spatial.transform import Rotation
        pos = self.pose[:3, 3].tolist()
        rot = Rotation.from_matrix(self.pose[:3, :3])
        quat = rot.as_quat().tolist()  # [qx, qy, qz, qw]
        return pos + quat


@dataclass
class VisualInfo:
    """Information about a visual element in a link."""
    mesh_path: str  # Can be "file://...", "package://...", or "primitive:box"
    scale: Tuple[float, float, float] = (1.0, 1.0, 1.0)
    offset_position: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    offset_orientation: Tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0)  # xyzw
    material_color: Optional[Tuple[float, float, float, float]] = None  # RGBA


@dataclass
class LinkState:
    """State of a link for rendering."""
    name: str
    position: Tuple[float, float, float]
    orientation: Tuple[float, float, float, float]  # xyzw quaternion
    scale: Tuple[float, float, float] = (1.0, 1.0, 1.0)
    mesh_resource: str = ""
    visual_offset_position: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    visual_offset_orientation: Tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0)
    material_color: Optional[Tuple[float, float, float, float]] = None


@dataclass
class RenderBody:
    """Represents a body (articulated or rigid) in the render scene."""
    name: str
    urdf_path: str
    links: Dict[str, LinkState] = field(default_factory=dict)
    

class GenericRenderEngine(ABC):
    """
    Abstract base class for render engine backends.
    
    This interface mirrors the structure of GenericPhysicsSimulation but is
    focused on rendering rather than physics. All render backends (pyrender,
    viser, etc.) must implement this interface.
    
    Key design decisions:
    1. Synchronized rendering: render() is called explicitly, triggered by
       SimulationState callbacks for deterministic results.
    2. Mesh caching: Meshes are cached globally to share across backends.
    3. Headless support: Backends should detect and configure EGL/OSMesa
       automatically for headless operation.
    """
    
    def __init__(self, mode: RenderMode = RenderMode.OFFSCREEN):
        """
        Initialize the render engine.
        
        Args:
            mode: The rendering mode (offscreen, interactive, or hybrid)
        """
        self._mode = mode
        self._bodies: Dict[str, RenderBody] = {}
        self._cameras: Dict[str, RenderCamera] = {}
        self._mesh_cache: Dict[str, Any] = {}  # Shared mesh cache
        self._is_running = False
        self._capabilities: Optional[RenderEngineCapabilities] = None
    
    @property
    def mode(self) -> RenderMode:
        """Get the current render mode."""
        return self._mode
    
    @property
    def bodies(self) -> Dict[str, RenderBody]:
        """Get all bodies in the scene."""
        return self._bodies
    
    @property
    def cameras(self) -> Dict[str, RenderCamera]:
        """Get all cameras in the scene."""
        return self._cameras
    
    @abstractmethod
    def get_capabilities(self) -> RenderEngineCapabilities:
        """
        Get the capabilities of this render backend.
        
        Returns:
            RenderEngineCapabilities describing what this backend supports.
        """
        pass
    
    @abstractmethod
    def start(self) -> bool:
        """
        Start the render engine.
        
        For interactive backends, this may start a server.
        For offscreen backends, this initializes the rendering context.
        
        Returns:
            True if successfully started.
        """
        pass
    
    @abstractmethod
    def stop(self) -> None:
        """
        Stop the render engine and release resources.
        """
        pass
    
    @abstractmethod
    def add_body(
        self,
        name: str,
        urdf_path: str,
        position: Tuple[float, float, float] = (0, 0, 0),
        orientation: Tuple[float, float, float, float] = (0, 0, 0, 1),
    ) -> bool:
        """
        Add a body to the render scene.
        
        Args:
            name: Unique identifier for the body
            urdf_path: Path to the URDF file (can be package:// or file://)
            position: Initial position [x, y, z]
            orientation: Initial orientation quaternion [qx, qy, qz, qw]
            
        Returns:
            True if body was added successfully.
        """
        pass
    
    @abstractmethod
    def remove_body(self, name: str) -> bool:
        """
        Remove a body from the render scene.
        
        Args:
            name: The body identifier to remove.
            
        Returns:
            True if body was removed successfully.
        """
        pass
    
    @abstractmethod
    def update_link_poses(
        self,
        body_name: str,
        link_states: List[LinkState],
    ) -> None:
        """
        Update the poses of links for a body.
        
        This is the primary method for updating the scene state from
        SimulationState messages.
        
        Args:
            body_name: The body identifier
            link_states: List of LinkState with updated poses
        """
        pass
    
    @abstractmethod
    def add_camera(
        self,
        name: str,
        frame_id: str,
        intrinsics: CameraIntrinsics,
        pose: Optional[np.ndarray] = None,
    ) -> bool:
        """
        Add a camera to the scene.
        
        Args:
            name: Unique identifier for the camera
            frame_id: TF frame ID for the camera
            intrinsics: Camera intrinsic parameters
            pose: Optional initial pose as 4x4 matrix
            
        Returns:
            True if camera was added successfully.
        """
        pass
    
    @abstractmethod
    def remove_camera(self, name: str) -> bool:
        """
        Remove a camera from the scene.
        
        Args:
            name: The camera identifier to remove.
            
        Returns:
            True if camera was removed successfully.
        """
        pass
    
    @abstractmethod
    def update_camera_pose(
        self,
        name: str,
        pose: np.ndarray,
    ) -> None:
        """
        Update a camera's pose.
        
        Args:
            name: The camera identifier
            pose: New pose as 4x4 transformation matrix
        """
        pass
    
    @abstractmethod
    def last_color_image(self, name: str) -> Optional[np.ndarray]:
        """Color image the camera rendered last, or None; engines that cache none return None."""
        return None

    def render_camera(self, name: str) -> Tuple[Optional[np.ndarray], Optional[np.ndarray]]:
        """
        Render images from a specific camera.
        
        This method triggers rendering and returns the results immediately.
        For synchronized rendering with physics, call this after receiving
        a SimulationState update.
        
        Args:
            name: The camera identifier
            
        Returns:
            Tuple of (color_image, depth_image) as numpy arrays.
            Color is HxWx3 uint8 RGB, depth is HxW float32 in meters.
            Returns (None, None) if camera not found or render failed.
        """
        pass
    
    def render_all_cameras(self) -> Dict[str, Tuple[Optional[np.ndarray], Optional[np.ndarray]]]:
        """
        Render images from all cameras.
        
        Returns:
            Dict mapping camera name to (color_image, depth_image) tuple.
        """
        results = {}
        for name in self._cameras:
            results[name] = self.render_camera(name)
        return results
    
    def render_cameras(
        self,
        names: List[str],
    ) -> Dict[str, Tuple[Optional[np.ndarray], Optional[np.ndarray]]]:
        """
        Render the given cameras, as one batch where the backend supports it.

        Args:
            names: Camera identifiers.

        Returns:
            Dict mapping camera name to (color_image, depth_image) tuple.
        """
        return {name: self.render_camera(name) for name in names}

    @abstractmethod
    def get_camera_images(self, name: str) -> Tuple[Optional[np.ndarray], Optional[np.ndarray], Optional[np.ndarray]]:
        """
        Get the last rendered images from a camera without re-rendering.
        
        Args:
            name: The camera identifier
            
        Returns:
            Tuple of (color_image, depth_image, semantic_image).
            Returns (None, None, None) if camera not found.
        """
        pass
    
    # -------------------------------------------------------------------------
    # Optional methods with default implementations
    # -------------------------------------------------------------------------
    
    def set_background_color(self, color: Tuple[float, float, float]) -> None:
        """
        Set the scene background color.
        
        Args:
            color: RGB color values in range [0, 1]
        """
        pass  # Optional, backends can override
    
    def update_camera_image(
        self,
        name: str,
        color_image: Optional[np.ndarray] = None,
        depth_image: Optional[np.ndarray] = None,
    ) -> None:
        """
        Update the camera image display (for interactive backends).
        
        This method is used to display rendered images in interactive viewers
        (e.g., Viser GUI). It's typically called by hybrid render engines to
        forward images from the offscreen renderer to the interactive display.
        
        Args:
            name: Camera name
            color_image: RGB image array (H, W, 3) uint8
            depth_image: Depth image array (H, W) float32 (optional)
        """
        pass  # Optional, interactive backends can override
    
    def add_light(
        self,
        name: str,
        light_type: str = "directional",
        position: Tuple[float, float, float] = (0, 0, 5),
        intensity: float = 1.0,
        color: Tuple[float, float, float] = (1, 1, 1),
    ) -> bool:
        """
        Add a light to the scene.
        
        Args:
            name: Unique identifier for the light
            light_type: Type of light ('directional', 'point', 'spot')
            position: Light position
            intensity: Light intensity
            color: Light color RGB in range [0, 1]
            
        Returns:
            True if light was added successfully.
        """
        return False  # Optional, backends can override

    def create_viewer(self, **options: Any) -> Optional[Any]:
        """Open an interactive window on this engine's scene.

        Args:
            options: Backend viewer options, for example window size and camera.

        Returns:
            The viewer, or None when the backend has no interactive window.
        """
        return None
    
    def update_from_simulation_state(self, msg: Any) -> None:
        """
        Update the render scene from a SimulationState message.
        
        This is a convenience method that processes a complete SimulationState
        message and updates all bodies accordingly.
        
        Args:
            msg: SimulationState ROS2 message
        """
        for obj in msg.objects:
            # Check if body exists, if not try to add it
            if obj.name not in self._bodies:
                if obj.urdf_path:
                    self.add_body(obj.name, obj.urdf_path)
            
            # Convert message links to LinkState objects
            link_states = []
            for link in obj.links:
                link_state = LinkState(
                    name=link.name,
                    position=(link.pose.position.x, link.pose.position.y, link.pose.position.z),
                    orientation=(
                        link.pose.orientation.x,
                        link.pose.orientation.y,
                        link.pose.orientation.z,
                        link.pose.orientation.w,
                    ),
                    scale=(link.scale.x, link.scale.y, link.scale.z),
                    mesh_resource=link.mesh_resource,
                    visual_offset_position=(
                        link.visual_offset.position.x,
                        link.visual_offset.position.y,
                        link.visual_offset.position.z,
                    ),
                    visual_offset_orientation=(
                        link.visual_offset.orientation.x,
                        link.visual_offset.orientation.y,
                        link.visual_offset.orientation.z,
                        link.visual_offset.orientation.w,
                    ),
                )
                link_states.append(link_state)
            
            self.update_link_poses(obj.name, link_states)
    
    # -------------------------------------------------------------------------
    # Mesh caching utilities (shared across backends)
    # -------------------------------------------------------------------------
    
    def get_cached_mesh(self, path: str) -> Optional[Any]:
        """
        Get a cached mesh if available.
        
        Args:
            path: The mesh path (resolved to absolute path)
            
        Returns:
            The cached mesh object or None
        """
        return self._mesh_cache.get(path)
    
    def cache_mesh(self, path: str, mesh: Any) -> None:
        """
        Cache a loaded mesh.
        
        Args:
            path: The mesh path (resolved to absolute path)
            mesh: The mesh object to cache
        """
        self._mesh_cache[path] = mesh
    
    def clear_mesh_cache(self) -> None:
        """Clear the mesh cache."""
        self._mesh_cache.clear()
