# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

std_msgs/Header header
string base_frame_id
uint64 capture_cohort_id
uint64 profile_generation
uint32 contributing_camera_count
float32 source_stamp_span_ms
string[] calibration_sha256s
uint64[] calibration_epochs
string association_policy_identity
string characterization_policy_identity
semantic_vision_msgs/MultiviewObjectHypothesis[] hypotheses
