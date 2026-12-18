# SPDX-FileCopyrightText: (C) 2026 Intel Corporation
#
# SPDX-License-Identifier: Apache-2.0

# SharedMemoryFrame — per-frame pointer into a SharedMemoryRegion.
#
# Published on /ipu7/camera<index>/<stream>/shm/frame with QoS
# { reliability: BEST_EFFORT, durability: VOLATILE, history: KEEP_LAST(1) }.
#
# This message carries no pixel data — only the slot index into the region
# described by the matching latched SharedMemoryRegion message. Consumers:
#   1. Subscribe to .../shm/region (latched) and receive the memfd via
#      SCM_RIGHTS on the socket_path it advertises.
#   2. Subscribe to .../shm/frame and read buffer[slot_index * slot_size]
#      on every callback.
#
# region_id must equal the region_id of the matching latched descriptor;
# subscribers must sanity-check this on every frame to catch races against
# region recreation.
#
# hw_stamp is the camera hardware timestamp rebased to ROS time.
# header.stamp is the ROS time at publish and is
# what message_filters uses for cross-stream alignment.
#
# frame_seq is a monotonic per-(camera,stream) counter within an allocation.
# Consumers use slot_index; producers may skip slots held by in-process leases.

std_msgs/Header header
string    region_id
uint32    slot_index
uint32    frame_seq
builtin_interfaces/Time hw_stamp
uint32    exposure_us
float32   gain
# Producer-side conversion/alignment and copy into shared memory, ms.
# Lets consumers break down latency: capture(hw_stamp) -> convert -> publish(header.stamp).
float32   convert_ms
