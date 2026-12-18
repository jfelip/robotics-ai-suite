# SPDX-FileCopyrightText: (C) 2026 Intel Corporation
#
# SPDX-License-Identifier: Apache-2.0

# SharedMemoryRegion — descriptor of one shared-memory ring, published once
# per stream on a latched topic (transient_local, depth 1).
#
# Consumers read this descriptor on connect, open the region, then use
# SharedMemoryFrame messages to learn which slot to read every frame.
#
# Surface (single allocation):
#   The producer creates one anonymous memfd of size n_slots * slot_size,
#   mmaps it for writing, and serves the file descriptor over an AF_UNIX
#   SOCK_STREAM socket at `socket_path`.  Subscribers connect and receive
#   the memfd via SCM_RIGHTS, then mmap it.  The fd carries a kernel
#   reference to the same physical pages — zero copy on read.
#
# Wire protocol on `socket_path`:
#   On connection accept the producer immediately sends one message with
#   one fd in SCM_RIGHTS and a 24-byte payload:
#     uint32 magic     = 0x554D4653 ('USMF', little-endian)
#     uint32 version   = 1
#     uint64 total_bytes
#     uint32 n_slots
#     uint32 slot_size
#   then closes the connection.  Subscribers must verify magic/version
#   and (n_slots, slot_size, total_bytes) match this descriptor before
#   trusting the fd.
#
# Layout of the region memory:
#   n_slots frames, each slot_size bytes, packed contiguously.
#   slot k starts at byte offset  k * slot_size.
#   Packed pixel rows occupy height * stride bytes, with width pixels per row and
#   pixel_format (DRM fourcc: "YUYV","NV12","Z16","Y8", etc.).
#
# stream_type uses the camera-independent stream classifications below.
#
# When the region is recreated (e.g. resolution change / recovery) the
# publisher republishes SharedMemoryRegion with a new socket_path; the
# transient_local QoS delivers it to every live subscriber.

std_msgs/Header header
string    region_id            # Producer-defined allocation identity.
uint32    n_slots
uint32    slot_size            # bytes per frame
uint32    width
uint32    height
uint32    stride               # bytes per row (plane 0)
string    pixel_format         # DRM fourcc: "YUYV", "NV12", "Z16", "Y8"
uint8     stream_type          # 0 color, 1 depth, 2 ir_l, 3 ir_r, 4 conf
string    socket_path          # AF_UNIX path; recv memfd via SCM_RIGHTS
