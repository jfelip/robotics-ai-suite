# Copyright (c) 2025 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""
Global mesh cache for render backends.

Provides a shared, thread-safe cache for loaded meshes that can be used
across multiple render backends to avoid redundant loading and memory usage.
"""

import os
import threading
from typing import Dict, Optional, Any, List
from dataclasses import dataclass
import hashlib

try:
    import trimesh
    HAS_TRIMESH = True
except ImportError:
    HAS_TRIMESH = False


@dataclass
class CachedMesh:
    """Cached mesh with metadata."""
    mesh: Any
    path: str
    size_bytes: int
    load_time_ms: float
    access_count: int = 0
    last_access_time: float = 0.0


class MeshCache:
    """
    Thread-safe global mesh cache.
    
    This cache stores loaded trimesh objects to avoid redundant loading.
    It supports:
    - Maximum memory limit (LRU eviction)
    - Cache statistics
    - Preloading from URDF files
    """
    
    # Singleton instance
    _instance: Optional['MeshCache'] = None
    _lock = threading.Lock()
    
    def __new__(cls, max_memory_mb: float = 500.0):
        """Get or create singleton instance."""
        if cls._instance is None:
            with cls._lock:
                if cls._instance is None:
                    instance = super().__new__(cls)
                    instance._initialized = False
                    cls._instance = instance
        return cls._instance
    
    def __init__(self, max_memory_mb: float = 500.0):
        """
        Initialize the mesh cache.
        
        Args:
            max_memory_mb: Maximum memory usage in megabytes
        """
        if self._initialized:
            return
        
        self._cache: Dict[str, CachedMesh] = {}
        self._cache_lock = threading.RLock()
        self._max_memory_bytes = int(max_memory_mb * 1024 * 1024)
        self._current_memory_bytes = 0
        self._hits = 0
        self._misses = 0
        self._initialized = True
    
    def get(self, path: str) -> Optional[Any]:
        """
        Get a mesh from cache.
        
        Args:
            path: Absolute path to the mesh file
            
        Returns:
            trimesh.Trimesh or None if not cached
        """
        with self._cache_lock:
            if path in self._cache:
                entry = self._cache[path]
                entry.access_count += 1
                import time
                entry.last_access_time = time.time()
                self._hits += 1
                # Return a copy to prevent modification
                return entry.mesh.copy() if hasattr(entry.mesh, 'copy') else entry.mesh
            
            self._misses += 1
            return None
    
    def put(self, path: str, mesh: Any, load_time_ms: float = 0.0) -> bool:
        """
        Store a mesh in cache.
        
        Args:
            path: Absolute path to the mesh file
            mesh: trimesh.Trimesh object
            load_time_ms: Time taken to load the mesh
            
        Returns:
            True if stored successfully
        """
        if mesh is None:
            return False
        
        # Estimate mesh size
        size_bytes = self._estimate_mesh_size(mesh)
        
        with self._cache_lock:
            # Check if already cached
            if path in self._cache:
                return True
            
            # Evict if necessary
            while self._current_memory_bytes + size_bytes > self._max_memory_bytes:
                if not self._evict_lru():
                    break  # Nothing to evict
            
            # Store
            import time
            entry = CachedMesh(
                mesh=mesh,
                path=path,
                size_bytes=size_bytes,
                load_time_ms=load_time_ms,
                access_count=1,
                last_access_time=time.time(),
            )
            self._cache[path] = entry
            self._current_memory_bytes += size_bytes
            
            return True
    
    def _estimate_mesh_size(self, mesh: Any) -> int:
        """Estimate memory usage of a mesh."""
        if not HAS_TRIMESH or not isinstance(mesh, trimesh.Trimesh):
            return 1024  # Default estimate
        
        try:
            # Vertices: N x 3 x 8 bytes (float64)
            vertices_bytes = mesh.vertices.nbytes if hasattr(mesh.vertices, 'nbytes') else 0
            # Faces: M x 3 x 4 bytes (int32)
            faces_bytes = mesh.faces.nbytes if hasattr(mesh.faces, 'nbytes') else 0
            # Normals, colors, etc.
            extras = 0
            if hasattr(mesh, 'vertex_normals'):
                extras += mesh.vertex_normals.nbytes if hasattr(mesh.vertex_normals, 'nbytes') else 0
            
            return vertices_bytes + faces_bytes + extras + 1024  # +1KB overhead
        except Exception:
            return 1024
    
    def _evict_lru(self) -> bool:
        """Evict least recently used entry."""
        if not self._cache:
            return False
        
        # Find LRU entry
        lru_path = min(self._cache.keys(), 
                       key=lambda k: self._cache[k].last_access_time)
        
        entry = self._cache.pop(lru_path)
        self._current_memory_bytes -= entry.size_bytes
        return True
    
    def clear(self):
        """Clear all cached meshes."""
        with self._cache_lock:
            self._cache.clear()
            self._current_memory_bytes = 0
    
    def get_stats(self) -> Dict[str, Any]:
        """Get cache statistics."""
        with self._cache_lock:
            total_requests = self._hits + self._misses
            hit_rate = self._hits / total_requests if total_requests > 0 else 0.0
            
            return {
                'entries': len(self._cache),
                'memory_used_mb': self._current_memory_bytes / (1024 * 1024),
                'memory_max_mb': self._max_memory_bytes / (1024 * 1024),
                'hits': self._hits,
                'misses': self._misses,
                'hit_rate': hit_rate,
            }
    
    def preload_from_urdf(self, urdf_path: str) -> int:
        """
        Preload all meshes from a URDF file.
        
        Args:
            urdf_path: Path to URDF file
            
        Returns:
            Number of meshes loaded
        """
        if not os.path.exists(urdf_path):
            return 0
        
        try:
            from urdf_parser_py.urdf import URDF
            from .utils import resolve_package_path, load_mesh
        except ImportError:
            return 0
        
        try:
            robot = URDF.from_xml_file(urdf_path)
            urdf_dir = os.path.dirname(urdf_path)
            count = 0
            
            for link in robot.links:
                if not link.visual:
                    continue
                
                visuals = link.visual if isinstance(link.visual, list) else [link.visual]
                for visual in visuals:
                    if not visual or not visual.geometry:
                        continue
                    
                    if hasattr(visual.geometry, 'mesh') and visual.geometry.mesh:
                        mesh_filename = visual.geometry.mesh.filename
                        mesh_path = resolve_package_path(mesh_filename)
                        
                        if not mesh_path or not os.path.exists(mesh_path):
                            mesh_path = os.path.join(urdf_dir, mesh_filename)
                        
                        if mesh_path and os.path.exists(mesh_path):
                            if self.get(mesh_path) is None:
                                import time
                                start = time.time()
                                mesh = load_mesh(mesh_path, cache=None)
                                load_time = (time.time() - start) * 1000
                                
                                if mesh is not None:
                                    self.put(mesh_path, mesh, load_time)
                                    count += 1
            
            return count
            
        except Exception as e:
            print(f"Error preloading meshes from {urdf_path}: {e}")
            return 0


# Global cache instance
_mesh_cache: Optional[MeshCache] = None


def get_mesh_cache(max_memory_mb: float = 500.0) -> MeshCache:
    """
    Get the global mesh cache instance.
    
    Args:
        max_memory_mb: Maximum memory for cache (only used on first call)
        
    Returns:
        MeshCache singleton instance
    """
    global _mesh_cache
    if _mesh_cache is None:
        _mesh_cache = MeshCache(max_memory_mb)
    return _mesh_cache
