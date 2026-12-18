# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

# Complete grid identity. Units and validation are defined in
# docs/ROS2_MESSAGE_SCHEMA_REFERENCE.md.
uint32 schema_version
uint32 nx
uint32 ny
uint32 nz
float32 voxel_size_m
geometry_msgs/Point origin_m
string<=128 frame_id
uint64 configuration_id
uint64 cache_generation
uint64 configuration_commit_sequence
uint64 flag_layout_version
