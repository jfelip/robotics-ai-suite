#!/usr/bin/env python3
# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import sys
import os
import argparse
import time
import numpy as np
import trimesh
import viser

# Add repo root to path to import psv_core
current_dir = os.path.dirname(os.path.abspath(__file__))
repo_root = os.path.dirname(current_dir)
sys.path.append(repo_root)

try:
    from psv_core.scene_manager import SceneManager
except ImportError:
    # Fallback if psv_core is not in path directly, try adding src/ros-pkg...
    # Adjust this based on actual workspace structure if needed
    sys.path.append(os.path.join(repo_root, "psv_core"))
    from psv_core.scene_manager import SceneManager

# Mock classes for SceneManager
class MockVector3:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = x, y, z

class MockQuaternion:
    def __init__(self, x=0.0, y=0.0, z=0.0, w=1.0):
        self.x, self.y, self.z, self.w = x, y, z, w

class MockPose:
    def __init__(self):
        self.position = MockVector3()
        self.orientation = MockQuaternion()

class MockLink:
    def __init__(self, name, resource):
        self.name = name
        self.mesh_resource = resource
        self.pose = MockPose()
        self.scale = MockVector3(1.0, 1.0, 1.0)
        self.visual_offset = MockPose()

class MockObject:
    def __init__(self, name):
        self.name = name
        self.links = []

class MockState:
    def __init__(self):
        self.objects = []

def main():
    parser = argparse.ArgumentParser(description="Debug mesh loading: Raw Trimesh vs SceneManager")
    parser.add_argument("mesh_path", help="Path to mesh file (local path, file://, or package://)")
    args = parser.parse_args()

    print("Starting Viser Server...")
    server = viser.ViserServer(label="Mesh Debugger")
    server.scene.add_grid("grid", width=10, height=10)
    server.scene.add_frame("world", show_axes=True)

    # 1. Raw Trimesh Load (Reference)
    print(f"\n--- Loading raw mesh with trimesh: {args.mesh_path} ---")
    try:
        # Handle package:// manually for raw load if needed, or just assume local path for raw test
        raw_path = args.mesh_path
        if raw_path.startswith("file://"):
            raw_path = raw_path.replace("file://", "")
        
        if os.path.exists(raw_path):
            mesh = trimesh.load(raw_path)
            if isinstance(mesh, trimesh.Scene):
                if len(mesh.geometry) > 0:
                    # to_geometry() applies scene-graph transforms before
                    # merging (the old .geometry.values() path lost them).
                    mesh = mesh.to_geometry()
                else:
                    mesh = None
            
            if mesh:
                server.scene.add_mesh_trimesh(
                    "/raw_mesh",
                    mesh,
                    position=(1.0, 0.0, 0.0), # Offset by 1m X
                    wxyz=(1.0, 0.0, 0.0, 0.0)
                )
                server.scene.add_label("/raw_mesh/label", "Raw Trimesh (Offset +1m X)")
                print("Raw mesh loaded successfully at x=1.0")
                print(f"Extents: {mesh.extents}")
                if hasattr(mesh, 'units'):
                    print(f"Units: {mesh.units}")
            else:
                print("Loaded mesh is empty.")
        else:
            print(f"File not found for raw load: {raw_path}")
    except Exception as e:
        print(f"Failed to load raw mesh: {e}")

    # 2. SceneManager Load (Test Subject)
    print("\n--- Loading mesh via SceneManager ---")
    try:
        manager = SceneManager(server)
        
        state = MockState()
        obj = MockObject("manager_obj")
        
        # Ensure resource string is formatted correctly for SceneManager
        resource = args.mesh_path
        if not resource.startswith("package://") and not resource.startswith("file://") and not resource.startswith("primitive:"):
            resource = f"file://{os.path.abspath(resource)}"
            
        link = MockLink("link", resource)
        obj.links.append(link)
        state.objects.append(obj)
        
        manager.update_simulation_state(state)
        server.scene.add_label("/manager_obj/link/label", "SceneManager (Origin)")
        print("SceneManager update called. Check origin (0,0,0).")
        
    except Exception as e:
        print(f"SceneManager failed: {e}")

    print("\nServing on http://localhost:8080")
    print("Press Ctrl+C to stop.")
    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass

if __name__ == "__main__":
    main()
