# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

# One camera's complete depth/color observation.
string<=64 camera_id
ImagePayload depth
ImagePayload color
uint64 calibration_version
uint64 registration_version
geometry_msgs/TransformStamped depth_to_reference_transform
