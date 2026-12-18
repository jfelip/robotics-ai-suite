# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

# Source RGB header and camera optical frame are authoritative.
std_msgs/Header header
string stream_id
string optical_frame_id

# Inference provenance.
string model_name
string precision
string device
uint32 imgsz
uint64 profile_generation
uint32 mask_erosion_pixels
uint32 minimum_inference_interval_ms
string scheduling_policy
uint64 capture_cohort_id
uint32 capture_cohort_size
uint32 capture_cohort_index
float32 capture_cohort_span_ms
string class_manifest_id
string class_manifest_sha256

# Matched depth and calibration provenance.
std_msgs/Header depth_header
int64 depth_skew_ns
sensor_msgs/CameraInfo camera_info
string calibration_sha256
uint64 calibration_epoch
float32 depth_scale_m

# Active connectivity policy.
float32 continuity_absolute_floor_m
float32 continuity_inverse_depth_jump_m_inv
uint32 graph_erosion_layers
uint32 graph_maximum_depth_jump_mm
float32 pca_normal_observability_ratio
float32 pca_degeneracy_ratio
uint32 image_border_margin_pixels
float64 minimum_surface_area_m2
float64 minimum_component_surface_area_m2
string support_policy_identity

float32 geometry_ms
uint64 received_instance_arrays
uint64 published_surflet_arrays
uint64 dropped_missing_rgb
uint64 dropped_missing_depth
uint64 dropped_skew
uint64 dropped_geometry_mismatch

semantic_vision_msgs/SemanticSurflet[] surflets
