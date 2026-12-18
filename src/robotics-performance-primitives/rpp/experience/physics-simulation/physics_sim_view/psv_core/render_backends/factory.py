# Copyright (c) 2025 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""
Factory functions for creating render engine backends.

Provides a unified interface to instantiate render engines by name,
with automatic availability detection.
"""

import ctypes
import importlib.util
from typing import Dict, Optional

from .generic_render_engine import GenericRenderEngine, RenderMode


def get_available_backends() -> Dict[str, bool]:
    """
    Get a dictionary of backend names and their availability.

    Returns:
        Dict mapping backend name to availability boolean.
    """
    backends = {
        'pyrender': False,
        'sapien': False,
    }

    # Check pyrender availability without importing it (importing pyrender
    # locks PyOpenGL's platform and must be deferred until PYOPENGL_PLATFORM
    # is configured).  We use importlib to test importability.
    backends['pyrender'] = importlib.util.find_spec('pyrender') is not None

    # Checked without importing, like pyrender: SAPIEN loads its renderer on
    # import.
    backends['sapien'] = importlib.util.find_spec('sapien') is not None

    return backends


# Vulkan constants for hardware physical-device probing via libvulkan.so.1.
_VK_STRUCTURE_TYPE_APPLICATION_INFO = 0
_VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO = 1
_VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2 = 1000059001
_VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PCI_BUS_INFO_PROPERTIES_EXT = 1000212000
_VK_API_VERSION_1_1 = (1 << 22) | (1 << 12)
_VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU = 1
_VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU = 2


class _VkApplicationInfo(ctypes.Structure):
    _fields_ = [
        ('sType', ctypes.c_uint32),
        ('pNext', ctypes.c_void_p),
        ('pApplicationName', ctypes.c_char_p),
        ('applicationVersion', ctypes.c_uint32),
        ('pEngineName', ctypes.c_char_p),
        ('engineVersion', ctypes.c_uint32),
        ('apiVersion', ctypes.c_uint32),
    ]


class _VkInstanceCreateInfo(ctypes.Structure):
    _fields_ = [
        ('sType', ctypes.c_uint32),
        ('pNext', ctypes.c_void_p),
        ('flags', ctypes.c_uint32),
        ('pApplicationInfo', ctypes.c_void_p),
        ('enabledLayerCount', ctypes.c_uint32),
        ('ppEnabledLayerNames', ctypes.c_void_p),
        ('enabledExtensionCount', ctypes.c_uint32),
        ('ppEnabledExtensionNames', ctypes.c_void_p),
    ]


class _VkPhysicalDevicePropertiesHeader(ctypes.Structure):
    _fields_ = [
        ('apiVersion', ctypes.c_uint32),
        ('driverVersion', ctypes.c_uint32),
        ('vendorID', ctypes.c_uint32),
        ('deviceID', ctypes.c_uint32),
        ('deviceType', ctypes.c_uint32),
        ('deviceName', ctypes.c_char * 256),
        ('_rest', ctypes.c_byte * 1024),
    ]


class _VkPhysicalDevicePCIBusInfoPropertiesEXT(ctypes.Structure):
    _fields_ = [
        ('sType', ctypes.c_uint32),
        ('pNext', ctypes.c_void_p),
        ('pciDomain', ctypes.c_uint32),
        ('pciBus', ctypes.c_uint32),
        ('pciDevice', ctypes.c_uint32),
        ('pciFunction', ctypes.c_uint32),
    ]


class _VkPhysicalDeviceProperties2(ctypes.Structure):
    _fields_ = [
        ('sType', ctypes.c_uint32),
        ('pNext', ctypes.c_void_p),
        ('properties', _VkPhysicalDevicePropertiesHeader),
    ]


_VK_INTEL_VENDOR_ID = 0x8086
_ANV_COMPAT_LAYER_MANIFEST = 'VkLayer_rpp_svulkan2_anv_compat.json'


def _intel_anv_compat_layer_installed() -> bool:
    """Return True when the RPP Intel ANV Vulkan compatibility layer manifest is installed."""
    import os
    from pathlib import Path

    search_dirs = [
        Path('/usr/share/vulkan/implicit_layer.d'),
        Path('/etc/vulkan/implicit_layer.d'),
        Path.home() / '.local/share/vulkan/implicit_layer.d',
    ]
    for env_var in ('VK_ADD_LAYER_PATH', 'VK_LAYER_PATH'):
        raw = os.environ.get(env_var, '')
        for entry in raw.split(os.pathsep):
            if entry:
                search_dirs.append(Path(entry))
    return any((directory / _ANV_COMPAT_LAYER_MANIFEST).is_file() for directory in search_dirs)


def _probe_vulkan_hardware_gpus() -> tuple[bool, Optional[str]]:
    """Probe libvulkan.so.1 for hardware GPUs and return (found, preferred_pci_str).

    Prefers discrete GPUs over integrated GPUs and excludes software rasterizers
    such as Mesa llvmpipe (VK_PHYSICAL_DEVICE_TYPE_CPU). Intel GPUs require the
    RPP ANV compatibility layer for SAPIEN 3.0.3 and are skipped when it is absent.
    """
    try:
        lib = ctypes.CDLL('libvulkan.so.1')
    except OSError:
        return False, None

    lib.vkCreateInstance.argtypes = [
        ctypes.POINTER(_VkInstanceCreateInfo), ctypes.c_void_p, ctypes.POINTER(ctypes.c_void_p)]
    lib.vkCreateInstance.restype = ctypes.c_int32
    lib.vkDestroyInstance.argtypes = [ctypes.c_void_p, ctypes.c_void_p]
    lib.vkEnumeratePhysicalDevices.argtypes = [
        ctypes.c_void_p, ctypes.POINTER(ctypes.c_uint32), ctypes.POINTER(ctypes.c_void_p)]
    lib.vkEnumeratePhysicalDevices.restype = ctypes.c_int32
    lib.vkGetPhysicalDeviceProperties.argtypes = [
        ctypes.c_void_p, ctypes.POINTER(_VkPhysicalDevicePropertiesHeader)]
    get_props2 = getattr(lib, 'vkGetPhysicalDeviceProperties2', None)
    if get_props2 is not None:
        get_props2.argtypes = [ctypes.c_void_p, ctypes.POINTER(_VkPhysicalDeviceProperties2)]

    app = _VkApplicationInfo(
        sType=_VK_STRUCTURE_TYPE_APPLICATION_INFO,
        apiVersion=_VK_API_VERSION_1_1,
    )
    info = _VkInstanceCreateInfo(
        sType=_VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO,
        pApplicationInfo=ctypes.addressof(app),
    )
    instance = ctypes.c_void_p()
    if lib.vkCreateInstance(ctypes.byref(info), None, ctypes.byref(instance)) != 0 or not instance.value:
        return False, None
    try:
        count = ctypes.c_uint32(0)
        if lib.vkEnumeratePhysicalDevices(instance, ctypes.byref(count), None) != 0 or count.value == 0:
            return False, None
        devices = (ctypes.c_void_p * count.value)()
        if lib.vkEnumeratePhysicalDevices(instance, ctypes.byref(count), devices) != 0:
            return False, None
        anv_compat = _intel_anv_compat_layer_installed()
        found = False
        best_rank = -1
        best_pci: Optional[str] = None
        for idx in range(count.value):
            pci_str: Optional[str] = None
            if get_props2 is not None:
                pci = _VkPhysicalDevicePCIBusInfoPropertiesEXT(
                    sType=_VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PCI_BUS_INFO_PROPERTIES_EXT,
                )
                props2 = _VkPhysicalDeviceProperties2(
                    sType=_VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2,
                    pNext=ctypes.addressof(pci),
                )
                get_props2(devices[idx], ctypes.byref(props2))
                api_version = props2.properties.apiVersion
                device_type = props2.properties.deviceType
                vendor_id = props2.properties.vendorID
                if pci.pciDomain or pci.pciBus or pci.pciDevice or pci.pciFunction:
                    pci_str = (f'pci:{pci.pciDomain:04x}:{pci.pciBus:02x}:'
                               f'{pci.pciDevice:02x}.{pci.pciFunction:x}')
            else:
                props = _VkPhysicalDevicePropertiesHeader()
                lib.vkGetPhysicalDeviceProperties(devices[idx], ctypes.byref(props))
                api_version = props.apiVersion
                device_type = props.deviceType
                vendor_id = props.vendorID

            if api_version < _VK_API_VERSION_1_1:
                continue

            if vendor_id == _VK_INTEL_VENDOR_ID and not anv_compat:
                continue

            if device_type == _VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU:
                rank = 2
            elif device_type == _VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU:
                rank = 1
            else:
                continue

            found = True
            if rank > best_rank:
                best_rank = rank
                best_pci = pci_str
        return found, best_pci
    finally:
        lib.vkDestroyInstance(instance, None)


def find_vulkan_hardware_gpu_pci() -> Optional[str]:
    """Return 'pci:DDDD:BB:DD.F' for the preferred hardware Vulkan GPU, or None."""
    _, pci_str = _probe_vulkan_hardware_gpus()
    return pci_str


def vulkan_hardware_gpu_available() -> bool:
    """Return True when Vulkan enumerates at least one hardware GPU.

    Accepts integrated and discrete GPUs (for example Intel ANV or AMD RADV)
    and excludes software rasterizers such as Mesa llvmpipe (CPU). Probed
    through libvulkan directly so selecting a backend does not import SAPIEN.
    """
    found, _ = _probe_vulkan_hardware_gpus()
    return found


def resolve_backend(backend: str) -> str:
    """Resolve 'auto' to the fastest backend this host can run.

    SAPIEN runs on any hardware Vulkan GPU; without one, the pyrender backend
    is used. Other names are returned unchanged.
    """
    backend = backend.lower()
    if backend != 'auto':
        return backend
    if get_available_backends()['sapien'] and vulkan_hardware_gpu_available():
        return 'sapien'
    return 'pyrender'


def create_render_engine(
    backend: str,
    mode: Optional[RenderMode] = None,
    **kwargs,
) -> GenericRenderEngine:
    """
    Create a render engine instance.

    Args:
        backend: 'pyrender', 'sapien', or 'auto' (see resolve_backend)
        mode: Optional render mode override
        **kwargs: Additional arguments passed to the backend constructor

    Returns:
        An instance of GenericRenderEngine

    Raises:
        ValueError: If the backend is unknown or not available
        ImportError: If required dependencies are missing
    """
    backend = resolve_backend(backend)
    available = get_available_backends()

    if backend not in available:
        raise ValueError(f"Unknown render backend: {backend}. "
                        f"Available backends: {list(available.keys())}")

    if not available[backend]:
        raise ImportError(f"Render backend '{backend}' is not available. "
                         f"Install required dependencies.")

    if backend == 'pyrender':
        from .render_engine_pyrender import RenderEnginePyrender
        if mode is None:
            mode = RenderMode.OFFSCREEN
        return RenderEnginePyrender(mode=mode, **kwargs)

    elif backend == 'sapien':
        from .render_engine_sapien import RenderEngineSapien
        if mode is None:
            mode = RenderMode.OFFSCREEN
        return RenderEngineSapien(mode=mode, **kwargs)

    else:
        raise ValueError(f"Unknown render backend: {backend}")
