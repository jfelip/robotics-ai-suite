# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

# Complete immutable TSDF product. Dense arrays have exactly nx*ny*nz elements.
uint32 schema_version
string<=64 field_instance_id
GridMetadata grid
CaptureProvenance provenance
uint64 product_sequence
builtin_interfaces/Time product_stamp
float32[<=8388608] tsdf_values
uint16[<=8388608] weights
uint8[<=8388608] flags
bool mask_applied
uint64 robot_model_version
uint64 mask_configuration_version
uint8 source_view
bool tsdf_normalized
float32 truncation_distance_m
