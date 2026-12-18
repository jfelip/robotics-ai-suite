# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Require the Level Zero GPU driver used by capture, without opening cameras."""

import ctypes
import subprocess


def main():
    ctypes.CDLL("libze_intel_gpu.so.1")
    loader = ctypes.CDLL("libze_loader.so.1")
    loader.zeInit.argtypes = [ctypes.c_uint32]
    loader.zeInit.restype = ctypes.c_uint32
    loader.zeDriverGet.argtypes = [ctypes.POINTER(ctypes.c_uint32), ctypes.c_void_p]
    loader.zeDriverGet.restype = ctypes.c_uint32
    result = loader.zeInit(1)
    assert result == 0, f"zeInit(GPU_ONLY) failed: {result:#x}"
    count = ctypes.c_uint32()
    result = loader.zeDriverGet(ctypes.byref(count), None)
    assert result == 0 and count.value > 0, (
        f"zeDriverGet failed: {result:#x}; drivers={count.value}"
    )
    print(f"PASS: Intel Level Zero GPU driver initialized; drivers={count.value}")
    result = subprocess.run(["rpp-sycl-ls"], capture_output=True, text=True, check=True)
    assert "[level_zero:gpu]" in result.stdout, (
        f"SYCL Level Zero GPU unavailable:\n{result.stdout}\n{result.stderr}"
    )
    print(result.stdout, end="")


if __name__ == "__main__":
    main()
