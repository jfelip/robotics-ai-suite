# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

# Complete immutable triangle-soup mesh product in grid-frame meters.
uint32 schema_version
string<=64 field_instance_id
GridMetadata grid
CaptureProvenance provenance
uint64 product_sequence
builtin_interfaces/Time product_stamp
uint64 source_tsdf_sequence
uint64 source_esdf_sequence
float32[<=67108864] vertices_xyz
float32[<=67108864] normals_xyz
float32[<=67108864] scalar_values
uint8[<=67108864] colors_rgba
uint8 color_mode
uint8 color_status
uint64 color_calibration_generation
uint32 colored_vertex_count
uint64 payload_bytes
