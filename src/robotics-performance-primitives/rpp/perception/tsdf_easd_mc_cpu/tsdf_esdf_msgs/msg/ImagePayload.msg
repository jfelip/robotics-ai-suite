# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

# Owned-copy image payload; never a raw pointer or retained DDS loan.
string<=32 encoding
uint32 width
uint32 height
uint32 step
bool is_bigendian
uint8[<=268435456] data
builtin_interfaces/Time source_stamp
uint64 source_sequence
string<=128 source_frame_id
