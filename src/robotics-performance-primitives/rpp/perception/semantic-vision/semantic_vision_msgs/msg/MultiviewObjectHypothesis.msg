# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

uint8 VALID_MEASURED=0
uint8 VALID_PARTIAL=1
uint8 CANONICAL_FALLBACK=2
uint8 IDENTITY_UNRESOLVED=3
uint8 AMBIGUOUS_ASSOCIATION=4
uint8 INSUFFICIENT_GEOMETRY=5

uint64 hypothesis_id
string hypothesis_hash
string label
uint8 result_state
int32 class_id
string class_name
semantic_vision_msgs/MultiviewSurfletRef[] member_surflets

uint32 accepted_point_count
string[] camera_ids
uint32[] camera_point_counts

geometry_msgs/Point arithmetic_visible_surface_centroid
geometry_msgs/Point visible_surface_geometric_median
geometry_msgs/Point exact_visible_aabb_min
geometry_msgs/Point exact_visible_aabb_max

bool principal_frame_valid
geometry_msgs/Pose visible_surface_principal_frame
geometry_msgs/Vector3 principal_eigenvalues
float64[9] camera_balanced_covariance

bool obb_valid
geometry_msgs/Pose visible_surface_obb_pose
geometry_msgs/Vector3 visible_surface_obb_size

bool base_aligned_frame_valid
geometry_msgs/Pose base_aligned_object_frame
bool canonical_completion_used
bool ambiguous_association
