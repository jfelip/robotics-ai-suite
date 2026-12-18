# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

# Complete immutable ESDF product. Dense arrays have exactly nx*ny*nz elements.
uint32 schema_version
string<=64 field_instance_id
GridMetadata grid
CaptureProvenance provenance
uint64 product_sequence
builtin_interfaces/Time product_stamp
float32[<=8388608] distances_m
uint8[<=8388608] flags
uint64 source_tsdf_sequence
bool mask_applied
uint64 cache_generation
bool esdf_in_meters
