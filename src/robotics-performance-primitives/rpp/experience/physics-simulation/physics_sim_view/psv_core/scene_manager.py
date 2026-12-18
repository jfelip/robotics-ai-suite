# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import viser
import numpy as np
import trimesh
import os
import xml.etree.ElementTree as ET
from typing import Dict, Any, Optional, List, Callable
from scipy.spatial.transform import Rotation

from psv_core.collision_geometry import geometry_to_trimesh, parse_collision_geometry
from psv_core.render_backends.utils import (
    resolve_package_path,
    get_collada_scale,
    format_number,
)
from psv_core.sensors.camera import CameraVisualizer
from psv_core.sensors.lidar import LidarVisualizer
from psv_core.sensors.wrench import WrenchVisualizer
from psv_core.sensors.contact import ContactVisualizer
from psv_core.sensors.constraint import ConstraintVisualizer


# ── Collision-geometry colour (translucent green wireframe) ──────────
_COLLISION_RGBA = (0.0, 1.0, 0.4, 0.35)

class ObjectVisualizer:
    def __init__(self, name: str, server: viser.ViserServer):
        self.name = name
        self.server = server
        self.links: Dict[str, viser.SceneNodeHandle] = {}
        self._mesh_cache = {}
        self.link_offsets: Dict[str, tuple] = {} # link_name -> (pos, quat)
        self.frame_handles: Dict[str, Dict[str, viser.SceneNodeHandle]] = {} # link_name -> {'ref': handle, 'visual': handle}
        self.show_frames = False

        # Collision-geometry overlay
        self._collision_parsed = False
        self._collision_info: Dict[str, List[dict]] = {}  # link_name -> [{mesh, offset_T}]
        self._collision_handles: Dict[str, List[viser.SceneNodeHandle]] = {}  # link_name -> [handle]
        self._show_collisions = False

    # ── Collision geometry helpers ────────────────────────────────────

    def parse_collision_geometry(self, urdf_path: str):
        """Parse collision elements from a URDF file on disk.

        Populates ``_collision_info`` with per-link lists of collision-mesh
        dicts containing a trimesh object and a 4×4 local offset transform.
        Call once per body; subsequent calls are a no-op.
        """
        if self._collision_parsed:
            return
        self._collision_parsed = True
        self._collision_info = parse_collision_geometry(urdf_path)

    @staticmethod
    def _collision_geom_to_trimesh(geom_el: ET.Element, urdf_path: str) -> Optional[trimesh.Trimesh]:
        """Convert a URDF <geometry> element into a trimesh object."""
        return geometry_to_trimesh(geom_el, urdf_path)

    def _add_collision_overlays_for_link(self, link_name: str):
        """Create translucent collision-mesh scene nodes for *link_name*."""
        if link_name not in self._collision_info:
            return
        if link_name in self._collision_handles:
            return  # already created

        handles: List[viser.SceneNodeHandle] = []
        for idx, col in enumerate(self._collision_info[link_name]):
            mesh: trimesh.Trimesh = col["mesh"].copy()
            T: np.ndarray = col["offset_T"]
            mesh.apply_transform(T)

            # Colour the mesh with a translucent green tint
            rgba8 = np.array([int(c * 255) for c in _COLLISION_RGBA], dtype=np.uint8)
            mesh.visual = trimesh.visual.ColorVisuals(
                mesh=mesh,
                face_colors=np.tile(rgba8, (len(mesh.faces), 1)),
            )

            path = f"/{self.name}/{link_name}/collision_{idx}"
            handle = self.server.scene.add_mesh_trimesh(
                path,
                mesh,
                visible=self._show_collisions,
            )
            handles.append(handle)
        self._collision_handles[link_name] = handles

    def set_collision_visibility(self, visible: bool):
        """Show or hide collision overlays for every link."""
        self._show_collisions = visible
        for handles in self._collision_handles.values():
            for h in handles:
                h.visible = visible

    # ── Frame visibility ───────────────────────────────────────────────

    def set_frame_visibility(self, visible: bool):
        self.show_frames = visible
        for link_name in self.links.keys():
            self._update_debug_frames(link_name)

    def _update_debug_frames(self, link_name: str):
        full_name = f"/{self.name}/{link_name}"
        
        if self.show_frames:
            # Ensure dict entry exists
            if link_name not in self.frame_handles:
                self.frame_handles[link_name] = {}
            
            # Reference Frame (Link Frame)
            # We attach it to the link node (full_name)
            # Since full_name is the mesh/frame node, adding a child frame at identity relative to it works.
            ref_path = f"{full_name}/ref_frame"
            self.frame_handles[link_name]['ref'] = self.server.scene.add_frame(
                ref_path,
                show_axes=True,
                axes_length=0.2,
                axes_radius=0.01
            )
            
            # Visual Frame (if offset exists)
            if link_name in self.link_offsets and self.link_offsets[link_name] is not None:
                off_pos, off_quat = self.link_offsets[link_name]
                vis_path = f"{full_name}/visual_frame"
                
                # Create dotted axes
                points = []
                colors = []
                axis_colors = [
                    [1.0, 0.0, 0.0], # R
                    [0.0, 1.0, 0.0], # G
                    [0.0, 0.0, 1.0]  # B
                ]
                
                axis_length = 0.1
                num_segments = 5
                step = axis_length / num_segments
                solid = step * 0.6
                
                for i in range(3): # X, Y, Z
                    axis_vec = np.zeros(3)
                    axis_vec[i] = 1.0
                    color = axis_colors[i]
                    
                    for j in range(num_segments):
                        start_dist = j * step
                        end_dist = start_dist + solid
                        
                        p_start = axis_vec * start_dist
                        p_end = axis_vec * end_dist
                        
                        points.append([p_start, p_end])
                        colors.append([color, color])

                self.frame_handles[link_name]['visual'] = self.server.scene.add_line_segments(
                    vis_path,
                    points=np.array(points),
                    colors=np.array(colors),
                    position=off_pos,
                    wxyz=off_quat,
                )
        else:
            # Remove frames if they exist
            if link_name in self.frame_handles:
                handles = self.frame_handles[link_name]
                if 'ref' in handles:
                    handles['ref'].remove()
                if 'visual' in handles:
                    handles['visual'].remove()
                del self.frame_handles[link_name] 

    def update_link(self, link_msg: Any):
        link_name = link_msg.name
        full_name = f"/{self.name}/{link_name}"
        
        # Extract pose
        pos = np.array([link_msg.pose.position.x, link_msg.pose.position.y, link_msg.pose.position.z])
        quat = np.array([link_msg.pose.orientation.w, link_msg.pose.orientation.x, link_msg.pose.orientation.y, link_msg.pose.orientation.z]) # wxyz
        
        # Check if link already exists
        if link_name in self.links:
            self.links[link_name].position = pos
            self.links[link_name].wxyz = quat
            return

        # Create new link visual
        mesh_to_render = None
        glb_data = None
        visual_offset_data = None
        
        # Handle Mesh Resource
        if link_msg.mesh_resource:
            if link_msg.mesh_resource.startswith("primitive:"):
                prim_type = link_msg.mesh_resource.split(":")[1]
                try:
                    if prim_type == "box":
                        mesh_to_render = trimesh.creation.box(extents=[1.0, 1.0, 1.0])
                    elif prim_type == "cylinder":
                        mesh_to_render = trimesh.creation.cylinder(radius=1.0, height=1.0)
                    elif prim_type == "sphere":
                        mesh_to_render = trimesh.creation.icosphere(radius=1.0)
                except Exception as e:
                    print(f"Failed to create primitive {prim_type}: {e}")
            else:
                mesh_path = resolve_package_path(link_msg.mesh_resource)
                if mesh_path and os.path.exists(mesh_path):
                    try:
                        mesh = None
                        if mesh_path in self._mesh_cache:
                            cached = self._mesh_cache[mesh_path]
                            if isinstance(cached, tuple) and cached[0] == 'glb':
                                glb_data = cached[1]
                                mesh_name = os.path.basename(mesh_path)
                                print(f"Loaded textured mesh: {mesh_name} (GLB, cached)")
                            else:
                                mesh = cached
                        else:
                            loaded = trimesh.load(mesh_path)
                            if isinstance(loaded, trimesh.Scene):
                                # Check if any geometry has a texture
                                has_texture = False
                                for geom in loaded.geometry.values():
                                    if (isinstance(geom.visual, trimesh.visual.TextureVisuals) and
                                        geom.visual.material is not None and
                                        hasattr(geom.visual.material, 'image') and
                                        geom.visual.material.image is not None):
                                        has_texture = True
                                        break

                                if has_texture:
                                    # Preserve textures by exporting as GLB
                                    glb_data = loaded.export(file_type='glb')
                                    self._mesh_cache[mesh_path] = ('glb', glb_data)
                                    mesh_name = os.path.basename(mesh_path)
                                    print(f"Loaded textured mesh: {mesh_name} (GLB, {len(glb_data)} bytes)")
                                else:
                                    # No textures - concatenate geometries
                                    if len(loaded.geometry) > 0:
                                        transformed_meshes = []
                                        for node_name in loaded.graph.nodes_geometry:
                                            transform, geometry_name = loaded.graph[node_name]
                                            geometry = loaded.geometry[geometry_name].copy()
                                            geometry.apply_transform(transform)
                                            transformed_meshes.append(geometry)
                                        if transformed_meshes:
                                            mesh = trimesh.util.concatenate(transformed_meshes)
                                    if mesh:
                                        self._mesh_cache[mesh_path] = mesh
                            else:
                                mesh = loaded
                                if mesh:
                                    self._mesh_cache[mesh_path] = mesh

                        if mesh:
                            mesh_to_render = mesh.copy()
                            
                            # Manual Collada scale fix
                            is_collada = mesh_path.lower().endswith('.dae')
                            collada_scale_applied = False
                            collada_scale_val = 1.0
                            
                            if is_collada:
                                collada_scale_val = get_collada_scale(mesh_path)
                                if collada_scale_val != 1.0:
                                    mesh_to_render.apply_scale(collada_scale_val)
                                    collada_scale_applied = True
                            
                            # Print mesh loading info with human-friendly numbers
                            n_verts = format_number(len(mesh_to_render.vertices))
                            n_faces = format_number(len(mesh_to_render.faces))
                            mesh_name = os.path.basename(mesh_path)
                            print(f"Loaded mesh: {mesh_name} | verts: {n_verts}, faces: {n_faces}")
                            
                            # Handle units
                            if not collada_scale_applied and hasattr(mesh, 'units') and mesh.units:
                                try:
                                    scale_factor = trimesh.units.unit_conversion(from_unit=mesh.units, to_unit='meters')
                                    mesh_to_render.apply_scale(scale_factor)
                                except Exception:
                                    pass

                            # Check for unreasonable size (likely mm vs m issue in Collada)
                            if is_collada:
                                try:
                                    extents = mesh_to_render.extents
                                    max_extent = np.max(extents)
                                    if max_extent > 50.0: # Threshold for "unreasonably large"
                                        print(f"[WARNING] Mesh {mesh_path} seems unreasonably large (max extent: {max_extent:.2f}).")
                                        print(f"  Declared Collada Scale: {collada_scale_val}")
                                        print(f"  Auto-scaling by 0.001 to correct potential unit mismatch.")
                                        mesh_to_render.apply_scale(0.001)
                                except Exception as e:
                                    print(f"Failed to check/fix mesh size: {e}")
                    except Exception as e:
                        print(f"Failed to load mesh {mesh_path}: {e}")

        if glb_data is not None:
            # Textured mesh - use GLB path to preserve textures
            s = 1.0
            if link_msg.scale:
                s = (link_msg.scale.x, link_msg.scale.y, link_msg.scale.z)
            self.links[link_name] = self.server.scene.add_glb(
                full_name,
                glb_data,
                scale=s,
                position=pos,
                wxyz=quat
            )
        elif mesh_to_render:
            # Apply scale from message
            if link_msg.scale:
                s = [link_msg.scale.x, link_msg.scale.y, link_msg.scale.z]
                mesh_to_render.apply_scale(s)

            # Apply visual offset
            if hasattr(link_msg, 'visual_offset'):
                off_pos = np.array([link_msg.visual_offset.position.x, link_msg.visual_offset.position.y, link_msg.visual_offset.position.z])
                # ROS uses xyzw, Scipy uses xyzw
                off_quat_xyzw = np.array([link_msg.visual_offset.orientation.x, link_msg.visual_offset.orientation.y, link_msg.visual_offset.orientation.z, link_msg.visual_offset.orientation.w])
                # Viser uses wxyz
                off_quat_wxyz = np.array([link_msg.visual_offset.orientation.w, link_msg.visual_offset.orientation.x, link_msg.visual_offset.orientation.y, link_msg.visual_offset.orientation.z])
                
                # Check if offset is identity (approx)
                # Note: [0,0,0,1] is identity quaternion in xyzw
                if not (np.allclose(off_pos, 0) and np.allclose(off_quat_xyzw, [0, 0, 0, 1])):
                    try:
                        R = Rotation.from_quat(off_quat_xyzw).as_matrix()
                        T = np.eye(4)
                        T[:3, :3] = R
                        T[:3, 3] = off_pos
                        mesh_to_render.apply_transform(T)
                        visual_offset_data = (off_pos, off_quat_wxyz)
                    except Exception as e:
                        print(f"Failed to apply visual offset: {e}")

            self.links[link_name] = self.server.scene.add_mesh_trimesh(
                full_name,
                mesh_to_render,
                position=pos,
                wxyz=quat
            )
        else:
            # Create a frame/transform node even if no mesh, so children can attach?
            # Or just a frame to visualize the link frame
            self.links[link_name] = self.server.scene.add_frame(
                full_name,
                position=pos,
                wxyz=quat,
                show_axes=False # User requested no axes on meshes
            )
        
        # Store offset and update debug frames
        self.link_offsets[link_name] = visual_offset_data
        self._update_debug_frames(link_name)

        # Lazily create collision overlays once the link's scene node exists
        if self._collision_parsed:
            self._add_collision_overlays_for_link(link_name)

class SceneManager:
    def __init__(self, server: viser.ViserServer, camera_folder=None, 
                 camera_toggle_callback: Optional[Callable[[str, bool], None]] = None):
        self._server = server
        self.objects: Dict[str, ObjectVisualizer] = {}
        self.robot_models: Dict[str, Any] = {} # name -> URDF
        
        # Sensor visualizers
        self.camera_viz = CameraVisualizer(
            server, 
            parent_folder=camera_folder,
            on_toggle_callback=camera_toggle_callback
        )
        self.lidar_viz = LidarVisualizer(server)
        self.wrench_viz = WrenchVisualizer(server)
        self.contact_viz = ContactVisualizer(server)
        self.constraint_viz = ConstraintVisualizer(server)
        self._show_contacts = False
        self._show_collisions = False

    def set_frame_visibility(self, visible: bool):
        """Toggle debug frames for all objects."""
        for obj in self.objects.values():
            obj.set_frame_visibility(visible)

    def set_collision_visibility(self, visible: bool):
        """Toggle collision geometry overlay for all bodies."""
        self._show_collisions = visible
        for obj in self.objects.values():
            obj.set_collision_visibility(visible)

    def set_contact_visibility(self, visible: bool):
        self._show_contacts = visible
        if not visible:
            self.contact_viz.clear()

    def update_simulation_state(self, msg: Any):
        """Update scene from SimulationState message."""
        # msg is SimulationState
        for obj in msg.objects:
            if obj.name not in self.objects:
                viz = ObjectVisualizer(obj.name, self._server)
                self.objects[obj.name] = viz

                # Parse collision geometry once from the URDF on disk
                if obj.urdf_path:
                    viz.parse_collision_geometry(obj.urdf_path)
                viz.set_collision_visibility(self._show_collisions)
            
            viz = self.objects[obj.name]
            for link in obj.links:
                viz.update_link(link)
        
        if self._show_contacts:
            self.contact_viz.update(msg.contacts)

    def add_robot_model(self, name: str, urdf_model: Any):
        """Store robot model for joint limits/info."""
        self.robot_models[name] = urdf_model

    def update_camera(self, name: str, msg: Any, info_msg: Optional[Any], 
                      transform: Optional[np.ndarray], frame_id: str, tf_error: Optional[str] = None,
                      near: float = 0.01, far: float = 100.0):
        self.camera_viz.update(name, msg, info_msg, transform, frame_id, tf_error, near, far)
        
    def update_lidar(self, name: str, msg: Any, transform: np.ndarray):
        self.lidar_viz.update(name, msg, transform)
        
    def update_wrench(self, name: str, msg: Any, transform: np.ndarray):
        self.wrench_viz.update(name, msg, transform)

    def update_constraint(self, name: str, msg: Any):
        self.constraint_viz.update(name, msg)
