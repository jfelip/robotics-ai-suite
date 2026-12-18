# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

# One depth/color camera calibration profile.
string<=64 camera_id
string<=128 depth_frame_id
string<=128 color_frame_id
uint32 width
uint32 height
float64[9] intrinsic_matrix
float64[<=14] distortion_coefficients
uint64 calibration_version
bool color_registered_to_depth
