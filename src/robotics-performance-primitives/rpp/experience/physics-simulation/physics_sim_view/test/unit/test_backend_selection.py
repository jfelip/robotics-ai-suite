# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Tests of the 'auto' render backend selection."""

import ctypes

import pytest

from psv_core.render_backends import factory


def test_explicit_backend_is_unchanged():
    assert factory.resolve_backend('pyrender') == 'pyrender'
    assert factory.resolve_backend('SAPIEN') == 'sapien'


def test_auto_uses_sapien_with_vulkan_gpu(monkeypatch):
    monkeypatch.setattr(factory, 'get_available_backends',
                        lambda: {'pyrender': True, 'sapien': True})
    monkeypatch.setattr(factory, 'vulkan_hardware_gpu_available', lambda: True)
    assert factory.resolve_backend('auto') == 'sapien'


def test_auto_falls_back_to_pyrender_without_vulkan_gpu(monkeypatch):
    monkeypatch.setattr(factory, 'get_available_backends',
                        lambda: {'pyrender': True, 'sapien': True})
    monkeypatch.setattr(factory, 'vulkan_hardware_gpu_available', lambda: False)
    assert factory.resolve_backend('auto') == 'pyrender'


def test_auto_falls_back_to_pyrender_without_sapien(monkeypatch):
    monkeypatch.setattr(factory, 'get_available_backends',
                        lambda: {'pyrender': True, 'sapien': False})
    monkeypatch.setattr(factory, 'vulkan_hardware_gpu_available', lambda: True)
    assert factory.resolve_backend('auto') == 'pyrender'


def test_vulkan_check_without_loader_library(monkeypatch):
    def missing(name):
        raise OSError(name)
    monkeypatch.setattr(ctypes, 'CDLL', missing)
    assert factory.vulkan_hardware_gpu_available() is False


def _make_fake_vulkan_lib(device_types, api_version=factory._VK_API_VERSION_1_1):
    def create_instance(_info, _alloc, instance_ptr):
        instance_ptr._obj.value = 1
        return 0

    def destroy_instance(_instance, _alloc):
        return None

    def enumerate_devices(_instance, count_ptr, devices):
        count_ptr._obj.value = len(device_types)
        if devices is not None:
            for idx in range(len(device_types)):
                devices[idx] = idx + 1
        return 0

    def get_props(device, props_ptr):
        props_ptr._obj.apiVersion = api_version
        props_ptr._obj.deviceType = device_types[device - 1]

    class FakeVulkan:
        vkCreateInstance = staticmethod(create_instance)
        vkDestroyInstance = staticmethod(destroy_instance)
        vkEnumeratePhysicalDevices = staticmethod(enumerate_devices)
        vkGetPhysicalDeviceProperties = staticmethod(get_props)

    return FakeVulkan()


def test_vulkan_check_accepts_integrated_and_discrete_gpus(monkeypatch):
    monkeypatch.setattr(ctypes, 'CDLL', lambda _name: _make_fake_vulkan_lib([4, 1]))
    assert factory.vulkan_hardware_gpu_available() is True

    monkeypatch.setattr(ctypes, 'CDLL', lambda _name: _make_fake_vulkan_lib([2]))
    assert factory.vulkan_hardware_gpu_available() is True


def test_vulkan_check_rejects_vulkan_1_0_only_gpus(monkeypatch):
    vk_1_0 = (1 << 22)
    monkeypatch.setattr(ctypes, 'CDLL', lambda _name: _make_fake_vulkan_lib([2], api_version=vk_1_0))
    assert factory.vulkan_hardware_gpu_available() is False
    assert factory.find_vulkan_hardware_gpu_pci() is None


def test_vulkan_check_rejects_cpu_only_software_rasterizer(monkeypatch):
    # VK_PHYSICAL_DEVICE_TYPE_CPU == 4 (e.g., Mesa llvmpipe)
    monkeypatch.setattr(ctypes, 'CDLL', lambda _name: _make_fake_vulkan_lib([4]))
    assert factory.vulkan_hardware_gpu_available() is False
    assert factory.find_vulkan_hardware_gpu_pci() is None
