# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

uint8 TENTATIVE=0
uint8 CONFIRMED=1
uint8 COASTING=2

uint64 track_id
uint64 tracking_epoch
string object_name
uint8 track_state
bool observed_now
bool grasp_ready

builtin_interfaces/Time first_seen
builtin_interfaces/Time last_seen
builtin_interfaces/Duration age
builtin_interfaces/Duration time_since_seen
uint32 observation_count
uint32 consecutive_observations
uint32 missed_update_count
float32 last_match_distance_m
float32 position_jitter_m
float32 temporal_consistency

string color_name
std_msgs/ColorRGBA representative_color
float32 color_confidence

semantic_vision_msgs/MultiviewObjectHypothesis latest_hypothesis
float32 voxel_size_m
geometry_msgs/Point[] occupied_voxel_centers
