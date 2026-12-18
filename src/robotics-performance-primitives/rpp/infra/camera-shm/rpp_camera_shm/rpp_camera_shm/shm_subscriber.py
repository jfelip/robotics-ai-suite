# SPDX-FileCopyrightText: (C) 2026 Intel Corporation
#
# SPDX-License-Identifier: Apache-2.0

"""
Memfd / AF_UNIX subscriber for the rpp_camera_msgs SharedMemoryRegion +
SharedMemoryFrame topic pair.

Wire protocol (mirror of producer; see SharedMemoryRegion.msg):
  1. Producer publishes SharedMemoryRegion with `socket_path` (AF_UNIX
     SOCK_STREAM) — RELIABLE, TRANSIENT_LOCAL, KEEP_LAST(1).
  2. Subscriber connects to `socket_path`.  Producer sends exactly one
     message containing one memfd in SCM_RIGHTS and a 24-byte payload:
        uint32 magic     = 0x554D4653 ('USMF', little-endian)
        uint32 version   = 1
        uint64 total_bytes
        uint32 n_slots
        uint32 slot_size
     and closes the connection.
  3. Subscriber mmap()s the memfd for reading and exposes each slot as
     a numpy.ndarray view (zero-copy alias of the same physical pages
     the producer is writing into).

Callback:
    cb(meta: SharedMemoryFrame, frame: numpy.ndarray) -> None
"""

from __future__ import annotations

import array
import mmap
import os
import socket
import struct
import threading
from dataclasses import dataclass
from typing import Callable, Optional

import numpy as np

from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)

from rpp_camera_msgs.msg import SharedMemoryFrame, SharedMemoryRegion


_MAGIC = 0x554D4653          # 'USMF'
_VERSION = 1
_HEADER_FMT = "<IIQII"       # magic, version, total_bytes, n_slots, slot_size
_HEADER_LEN = struct.calcsize(_HEADER_FMT)
assert _HEADER_LEN == 24


_QOS_REGION = QoSProfile(
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=1,
)

_QOS_FRAME = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    durability=QoSDurabilityPolicy.VOLATILE,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=2,
)


# DRM fourcc -> (numpy dtype, slot-view shape factory).  Stride is
# implied by the producer; for packed formats the consumer can derive it
# from width / pixel_format.  Slots are pixel data only (not stride
# padded) at present; if the producer starts publishing with stride !=
# natural row size the consumer can revisit.
_FORMAT_TABLE = {
    # Raw V4L2 fourcc names
    "BGR": ("uint8", lambda h, w: (h, w, 3)),
    "RGB": ("uint8", lambda h, w: (h, w, 3)),
    "YUYV": ("uint8", lambda h, w: (h, w, 2)),
    "UYVY": ("uint8", lambda h, w: (h, w, 2)),
    "NV12": ("uint8", lambda h, w: (h * 3 // 2, w)),
    "Z16": ("uint16", lambda h, w: (h, w)),
    "Y8": ("uint8", lambda h, w: (h, w)),
    # ROS sensor_msgs encoding strings (published by camera_manager.cpp)
    "bgr8": ("uint8", lambda h, w: (h, w, 3)),
    "rgb8": ("uint8", lambda h, w: (h, w, 3)),
    "mono8": ("uint8", lambda h, w: (h, w)),
    "mono16": ("uint16", lambda h, w: (h, w)),
    "yuv422_yuy2": ("uint8", lambda h, w: (h, w, 2)),
    "yuv422": ("uint8", lambda h, w: (h, w, 2)),
    "nv12": ("uint8", lambda h, w: (h * 3 // 2, w)),
    "bgra": ("uint8", lambda h, w: (h, w, 4)),
    "rgba": ("uint8", lambda h, w: (h, w, 4)),
    "bgra8": ("uint8", lambda h, w: (h, w, 4)),
    "rgba8": ("uint8", lambda h, w: (h, w, 4)),
}


@dataclass
class _Region:
    region_id: str
    n_slots: int
    slot_size: int
    width: int
    height: int
    stride: int
    pixel_format: str
    nbytes: int
    map_obj: mmap.mmap
    base_ptr: int
    slots: list


class _PtrArrayWrapper:
    """numpy __array_interface__ shim over a raw pointer (zero-copy).

    `data` is a 2-tuple ``(ptr, read_only)``.  We pass ``False`` so the
    resulting ndarray is writable -- required for downstream consumers
    that gate zero-copy on PyArray_ISWRITEABLE (e.g. OpenVINO's
    ``ov.Tensor(arr, shared_memory=True)``).  The mmap itself is mapped
    MAP_SHARED PROT_READ|PROT_WRITE, so writability is honored at the
    page-table level too.  Consumers must NOT actually write into the
    slot -- the producer owns the bytes.
    """

    def __init__(self, ptr: int, shape: tuple, dtype: str,
                 strides: tuple | None = None):
        ai = {
            "data": (ptr, False),
            "shape": shape,
            "typestr": np.dtype(dtype).str,
            "version": 3,
        }
        if strides is not None:
            ai["strides"] = strides
        self.__array_interface__ = ai


def _slot_view(base_ptr: int, slot_offset: int, shape: tuple,
               dtype: str, strides: tuple | None = None) -> np.ndarray:
    return np.asarray(
        _PtrArrayWrapper(base_ptr + slot_offset, shape, dtype, strides)
    )


def _mmap_base_address(m: mmap.mmap) -> int:
    """Return the kernel virtual address of an mmap object.

    `ctypes.from_buffer` requires a writable buffer, so we can't use it
    on PROT_READ mappings.  Instead we go via the buffer protocol: a
    memoryview's underlying address is exposed via numpy.frombuffer,
    which constructs a zero-copy ndarray whose .ctypes.data is the
    mapping's base virtual address.
    """
    arr = np.frombuffer(m, dtype=np.uint8)
    return int(arr.ctypes.data)


def _recv_memfd(socket_path: str, expected_total: int,
                expected_n_slots: int, expected_slot_size: int) -> int:
    """Connect to producer's AF_UNIX socket and return the received fd."""
    sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    try:
        sock.connect(socket_path)
        msg, ancdata, _flags, _addr = sock.recvmsg(
            _HEADER_LEN, socket.CMSG_LEN(struct.calcsize("i"))
        )
        if len(msg) != _HEADER_LEN:
            raise RuntimeError(
                f"short header from producer: {len(msg)} bytes"
            )

        magic, version, total_bytes, n_slots, slot_size = struct.unpack(
            _HEADER_FMT, msg
        )
        if magic != _MAGIC:
            raise RuntimeError(f"bad magic 0x{magic:08x}")
        if version != _VERSION:
            raise RuntimeError(f"unsupported version {version}")
        if (total_bytes != expected_total
                or n_slots != expected_n_slots
                or slot_size != expected_slot_size):
            raise RuntimeError(
                f"socket header mismatch: "
                f"total={total_bytes}/{expected_total} "
                f"slots={n_slots}/{expected_n_slots} "
                f"slot_size={slot_size}/{expected_slot_size}"
            )

        fd = -1
        for level, ctype, data in ancdata:
            if level == socket.SOL_SOCKET and ctype == socket.SCM_RIGHTS:
                fds = array.array("i")
                fds.frombytes(data[:len(data) - (len(data) % fds.itemsize)])
                if fds:
                    fd = fds[0]
                    break
        if fd < 0:
            raise RuntimeError("producer did not send a memfd via SCM_RIGHTS")
        return fd
    finally:
        sock.close()


class SharedMemoryFrameSubscriber:
    """Zero-copy ROS 2 subscriber for transport-neutral camera streams.

    Parameters
    ----------
    node :
        rclpy.Node owning the subscriptions.
    region_topic :
        e.g. "/ipu7/camera0/color/shm/region" (TRANSIENT_LOCAL).
    frame_topic :
        e.g. "/ipu7/camera0/color/shm/frame"  (BEST_EFFORT).
    callback :
        cb(meta: SharedMemoryFrame, frame: numpy.ndarray) -> None.
    """

    def __init__(
        self,
        node: Node,
        region_topic: str,
        frame_topic: str,
        callback: Callable[[SharedMemoryFrame, np.ndarray], None],
        frame_qos_depth: int = 10,
    ):
        self._node = node
        self._cb = callback
        self._lock = threading.Lock()
        self._region: Optional[_Region] = None

        frame_qos = QoSProfile(
            reliability=_QOS_FRAME.reliability,
            durability=_QOS_FRAME.durability,
            history=_QOS_FRAME.history,
            depth=frame_qos_depth,
        )
        self._sub_region = node.create_subscription(
            SharedMemoryRegion, region_topic, self._on_region, _QOS_REGION
        )
        self._sub_frame = node.create_subscription(
            SharedMemoryFrame, frame_topic, self._on_frame, frame_qos
        )

    def _on_region(self, msg: SharedMemoryRegion) -> None:
        try:
            new_region = self._import_region(msg)
        except Exception as exc:  # noqa: BLE001
            self._node.get_logger().error(
                f"shm region import failed for {msg.region_id}: {exc}"
            )
            return

        with self._lock:
            old = self._region
            self._region = new_region
        if old is not None:
            self._release_region(old)

        self._node.get_logger().info(
            f"shm region ready: {new_region.region_id} "
            f"{new_region.width}x{new_region.height} "
            f"{new_region.pixel_format} slots={new_region.n_slots} "
            f"socket={msg.socket_path}"
        )

    @property
    def pixel_format(self) -> str | None:
        """Return the pixel_format of the current region, or None."""
        with self._lock:
            return self._region.pixel_format if self._region else None

    def _import_region(self, msg: SharedMemoryRegion) -> _Region:
        if msg.pixel_format not in _FORMAT_TABLE:
            raise RuntimeError(f"unsupported pixel_format {msg.pixel_format!r}")
        if not msg.socket_path:
            raise RuntimeError("region has no socket_path")

        nbytes = int(msg.n_slots) * int(msg.slot_size)
        fd = _recv_memfd(msg.socket_path, nbytes,
                         int(msg.n_slots), int(msg.slot_size))
        try:
            # PROT_READ|PROT_WRITE on the consumer side does NOT let us
            # damage the producer (it's writing the same pages on its own
            # schedule); it only changes our local PTE permission bits so
            # downstream libraries (numpy/OpenVINO) that gate on
            # PyArray_ISWRITEABLE will accept the slot views as
            # zero-copy inputs.  We never actually write to the mapping.
            map_obj = mmap.mmap(
                fd, nbytes, mmap.MAP_SHARED,
                mmap.PROT_READ | mmap.PROT_WRITE,
            )
        finally:
            os.close(fd)

        base_ptr = _mmap_base_address(map_obj)

        dtype, shape_of = _FORMAT_TABLE[msg.pixel_format]
        shape = shape_of(int(msg.height), int(msg.width))
        # Compute strides if the producer is using stride padding.
        strides = self._compute_strides(
            msg.pixel_format, shape, int(msg.stride),
            int(msg.width), int(msg.height), dtype,
        )
        slots = [
            _slot_view(base_ptr, k * int(msg.slot_size), shape, dtype, strides)
            for k in range(int(msg.n_slots))
        ]

        return _Region(
            region_id=msg.region_id,
            n_slots=int(msg.n_slots),
            slot_size=int(msg.slot_size),
            width=int(msg.width),
            height=int(msg.height),
            stride=int(msg.stride),
            pixel_format=msg.pixel_format,
            nbytes=nbytes,
            map_obj=map_obj,
            base_ptr=base_ptr,
            slots=slots,
        )

    @staticmethod
    def _compute_strides(pixel_format: str, shape: tuple, stride: int,
                         width: int, height: int, dtype: str) -> Optional[tuple]:
        """Return numpy strides if the producer uses padded rows, else None.

        Returning None lets numpy compute C-contiguous strides (the
        old, tight-pack behavior).  Only emit explicit strides when the
        producer's stride differs from the natural row size; for non-
        packed formats (NV12) we fall back to tight pack.
        """
        if stride <= 0:
            return None
        itemsize = np.dtype(dtype).itemsize
        # Natural row size in bytes for packed formats (raw fourcc + ROS encodings):
        natural = {
            "BGR": width * 3,
            "RGB": width * 3,
            "bgr8": width * 3,
            "rgb8": width * 3,
            "bgra": width * 4,
            "rgba": width * 4,
            "bgra8": width * 4,
            "rgba8": width * 4,
            "YUYV": width * 2,
            "UYVY": width * 2,
            "yuv422_yuy2": width * 2,
            "yuv422": width * 2,
            "Y8": width * 1,
            "mono8": width * 1,
            "Z16": width * 2,
            "mono16": width * 2,
        }.get(pixel_format)
        if natural is None or stride == natural:
            return None
        # Build C-order strides with row stride overridden.
        # shape is (h, w, c) for BGR/RGB, (h, w, 2) for YUYV, (h, w) for Y8/Z16.
        if len(shape) == 3:
            return (stride, shape[2] * itemsize, itemsize)
        return (stride, itemsize)

    def _release_region(self, region: _Region) -> None:
        region.slots.clear()
        try:
            region.map_obj.close()
        except Exception:  # noqa: BLE001
            pass

    def _on_frame(self, msg: SharedMemoryFrame) -> None:
        with self._lock:
            region = self._region
        if region is None:
            return
        if msg.region_id != region.region_id:
            return
        if msg.slot_index >= region.n_slots:
            self._node.get_logger().warning(
                f"slot_index {msg.slot_index} out of range "
                f"(n_slots={region.n_slots})"
            )
            return
        view = region.slots[msg.slot_index]
        try:
            self._cb(msg, view)
        except Exception as exc:  # noqa: BLE001
            self._node.get_logger().error(f"shm callback raised: {exc!r}")

    def shutdown(self) -> None:
        if self._sub_region is not None:
            self._node.destroy_subscription(self._sub_region)
            self._sub_region = None
        if self._sub_frame is not None:
            self._node.destroy_subscription(self._sub_frame)
            self._sub_frame = None
        with self._lock:
            region = self._region
            self._region = None
        if region is not None:
            self._release_region(region)
