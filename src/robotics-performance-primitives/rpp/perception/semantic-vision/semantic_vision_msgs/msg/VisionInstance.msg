# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

# Single tracked / detected instance in one camera view (color frame).
std_msgs/Header header

uint32 track_id
int32 class_id
string class_name
float32 confidence
# Current detector evidence before temporal class stabilization
int32 observed_class_id
string observed_class_name
float32 observed_confidence

# Axis-aligned box in color image pixels: x1,y1,x2,y2
float32[4] bbox_xyxy

# Optional authoritative compact masks in the ROI below. Both are mono8 and
# have exactly roi_width x roi_height pixels.
int32 roi_x
int32 roi_y
uint32 roi_width
uint32 roi_height
sensor_msgs/Image pre_erosion_mask
sensor_msgs/Image eroded_mask
bool has_mask

# 0 = trust, 1 = ignore / wait; NaN when unsupported
float32 uncertainty
bool stable

# Temporal cues
uint32 age_frames
uint32 miss_count
# Stabilized class confidence; retained legacy field name
float32 conf_ema
# NaN when no scene-change evidence is available
float32 change_score

# Depth cues (aligned depth); NaN if unavailable
float32 depth_median_m
float32 depth_valid_frac
