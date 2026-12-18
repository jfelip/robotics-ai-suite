# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import os
import hashlib
from typing import Dict, List, Optional, Any
import numpy as np
import trimesh
from rich.console import Console
from rich.tree import Tree
from rich.table import Table
from rich import box

from psv_core.render_backends.utils import resolve_package_path, format_number

try:
    from urdf_parser_py.urdf import URDF, Link, Joint, Visual
except ImportError:
    # Fallback or mock for environments without urdf_parser_py
    class URDF:
        @staticmethod
        def from_xml_string(xml_string):
            raise NotImplementedError("urdf_parser_py not installed")

    class Link:
        pass

    class Joint:
        pass

    class Visual:
        pass


class URDFLoader:
    def __init__(self):
        self.robot_model: Optional[URDF] = None
        self.mesh_cache: Dict[str, trimesh.Trimesh] = {}
        self.console = Console(soft_wrap=True, width=400)
        self._last_hash = None
        self._should_print = False

    def load(self, urdf_content: str) -> URDF:
        """Load URDF from string content."""
        # Calculate MD5 hash to check for changes
        current_hash = hashlib.md5(urdf_content.encode('utf-8'), usedforsecurity=False).hexdigest()
        
        if self._last_hash == current_hash and self.robot_model is not None:
            self._should_print = False
            return self.robot_model
            
        self._last_hash = current_hash
        self._should_print = True
        self.robot_model = URDF.from_xml_string(urdf_content)
        return self.robot_model

    def resolve_path(self, path: str) -> Optional[str]:
        """Resolve package:// or file:// paths to absolute paths."""
        return resolve_package_path(path)

    def load_mesh(self, path: str) -> Optional[trimesh.Trimesh]:
        """Load a mesh from a path, using cache."""
        resolved_path = self.resolve_path(path)
        if not resolved_path or not os.path.exists(resolved_path):
            return None

        if resolved_path in self.mesh_cache:
            return self.mesh_cache[resolved_path]

        try:
            mesh = trimesh.load(resolved_path)
            if isinstance(mesh, trimesh.Scene):
                if len(mesh.geometry) > 0:
                    # to_geometry() applies scene-graph transforms before
                    # merging (the old .geometry.values() path lost them).
                    mesh = mesh.to_geometry()
                else:
                    return None
            self.mesh_cache[resolved_path] = mesh
            return mesh
        except Exception as e:
            print(f"Failed to load mesh {resolved_path}: {e}")
            return None

    def print_summary(self):
        """Print a detailed summary of the loaded URDF."""
        if not self._should_print:
            return

        if not self.robot_model:
            self.console.print("[red]No URDF loaded.[/red]")
            return

        tree = Tree(f"[bold blue]Robot: {self.robot_model.name}[/bold blue]")

        # Links Section
        links_branch = tree.add("[bold green]Links[/bold green]")
        for link_name, link in self.robot_model.link_map.items():
            link_node = links_branch.add(f"[yellow]{link_name}[/yellow]")
            
            if hasattr(link, "visual") and link.visual:
                visuals = link.visual if isinstance(link.visual, list) else [link.visual]
                for i, visual in enumerate(visuals):
                    if not visual or not visual.geometry:
                        continue
                    
                    if hasattr(visual.geometry, "filename"):
                        mesh_path = visual.geometry.filename
                        resolved_path = self.resolve_path(mesh_path)
                        mesh = self.load_mesh(mesh_path)
                        
                        filename_only = os.path.basename(mesh_path)
                        file_ext = os.path.splitext(filename_only)[1]

                        mesh_info = Table(box=box.SIMPLE, show_header=False)
                        mesh_info.add_column("Property", style="cyan")
                        mesh_info.add_column("Value", style="white")
                        
                        mesh_info.add_row("Type", "Mesh")
                        mesh_info.add_row("Filename", filename_only)
                        mesh_info.add_row("Extension", file_ext)
                        mesh_info.add_row("Full Path", resolved_path or "[red]Not Found[/red]")
                        
                        if mesh:
                            mesh_info.add_row("Vertices", format_number(len(mesh.vertices)))
                            mesh_info.add_row("Faces", format_number(len(mesh.faces)))
                            if hasattr(mesh, 'units') and mesh.units:
                                mesh_info.add_row("Units", str(mesh.units))
                        
                        link_node.add(mesh_info)
                    elif hasattr(visual.geometry, "size"):
                         link_node.add(f"[cyan]Box[/cyan]: {visual.geometry.size}")
                    elif hasattr(visual.geometry, "length") and hasattr(visual.geometry, "radius"):
                         link_node.add(f"[cyan]Cylinder[/cyan]: r={visual.geometry.radius}, l={visual.geometry.length}")
                    elif hasattr(visual.geometry, "radius"):
                         link_node.add(f"[cyan]Sphere[/cyan]: r={visual.geometry.radius}")

        # Joints Section
        joints_branch = tree.add("[bold magenta]Joints[/bold magenta]")
        for joint_name, joint in self.robot_model.joint_map.items():
            joint_node = joints_branch.add(f"[yellow]{joint_name}[/yellow]")
            
            joint_info = Table(box=box.SIMPLE, show_header=False)
            joint_info.add_column("Property", style="cyan")
            joint_info.add_column("Value", style="white")
            
            joint_info.add_row("Type", joint.type)
            joint_info.add_row("Parent", joint.parent)
            joint_info.add_row("Child", joint.child)
            
            if joint.limit:
                limit_str = f"Lower: {joint.limit.lower}, Upper: {joint.limit.upper}, Effort: {joint.limit.effort}, Vel: {joint.limit.velocity}"
                joint_info.add_row("Limits", limit_str)
            
            joint_node.add(joint_info)

        self.console.print(tree, overflow="fold")

    def get_link_visuals(self, link_name: str) -> List[Dict[str, Any]]:
        """Get visual elements for a specific link."""
        if not self.robot_model or link_name not in self.robot_model.link_map:
            return []

        link = self.robot_model.link_map[link_name]
        visuals = []

        if hasattr(link, "visual") and link.visual:
            # Handle single visual or list of visuals (urdf_parser_py variations)
            link_visuals = link.visual if isinstance(link.visual, list) else [link.visual]

            for visual in link_visuals:
                if not visual or not visual.geometry:
                    continue

                visual_data = {
                    "origin": self._get_origin(visual.origin),
                    "geometry": visual.geometry,
                    "material": visual.material,
                }
                visuals.append(visual_data)

        return visuals

    def _get_origin(self, origin) -> np.ndarray:
        """Convert URDF origin to 4x4 transform matrix."""
        if not origin:
            return np.eye(4)

        xyz = origin.xyz if origin.xyz else [0, 0, 0]
        rpy = origin.rpy if origin.rpy else [0, 0, 0]

        # Create translation matrix
        T = np.eye(4)
        T[:3, 3] = xyz

        # Create rotation matrix from RPY (Euler angles)
        # Using scipy if available, else simplified (identity for now to avoid complex math without scipy)
        try:
            from scipy.spatial.transform import Rotation

            R = Rotation.from_euler("xyz", rpy).as_matrix()
            T[:3, :3] = R
        except ImportError:
            pass  # Fallback to identity rotation if scipy missing

        return T

    def get_joint_info(self) -> Dict[str, Dict[str, Any]]:
        """Get joint information including limits and order."""
        if not self.robot_model:
            return {}
        
        info = {}
        # urdf_parser_py stores joints in a list in the order they appear in the file
        for i, joint in enumerate(self.robot_model.joints):
            if joint.type == 'fixed':
                continue
                
            limits = {'min': -3.14, 'max': 3.14, 'velocity': 1.0}
            if joint.limit:
                if joint.limit.lower is not None:
                    limits['min'] = joint.limit.lower
                if joint.limit.upper is not None:
                    limits['max'] = joint.limit.upper
                if joint.limit.velocity is not None:
                    limits['velocity'] = joint.limit.velocity
            
            info[joint.name] = {
                'index': i,
                'limits': limits,
                'type': joint.type
            }
        return info
