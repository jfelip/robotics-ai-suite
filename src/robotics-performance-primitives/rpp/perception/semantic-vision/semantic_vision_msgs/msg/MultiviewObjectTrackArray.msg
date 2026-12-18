# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

std_msgs/Header header
string base_frame_id
uint64 tracking_epoch
uint64 profile_generation
bool tracks_reset
bool unknown_present
uint32 unknown_count
uint64[] expired_track_ids
semantic_vision_msgs/MultiviewObjectTrack[] tracks
