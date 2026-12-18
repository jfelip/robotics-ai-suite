# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

# Binary voxel mask for robot collision geometry.
# header.stamp is the source joint-state timestamp and header.frame_id is the
# axis-aligned grid frame.
std_msgs/Header header

# Time at which mask generation completed.
builtin_interfaces/Time generated_stamp

# Monotonically increasing publisher sequence.
uint64 sequence

# Grid dimensions. Linear indices are x-fastest:
# i = z * size_y * size_x + y * size_x + x.
uint32 size_x
uint32 size_y
uint32 size_z

# Lower corner of voxel (0, 0, 0), expressed in header.frame_id.
geometry_msgs/Point origin

# Cubic voxel edge length and collision-geometry padding, in metres.
float32 voxel_size
float32 padding

# LSB-first packed bits. Voxel i is set when:
# (data[i >> 3] >> (i & 7)) & 1 == 1.
# A set bit means padded robot collision geometry intersects the voxel.
uint8 ENCODING_BITPACKED_LSB0=1
uint8 encoding
uint8[] data