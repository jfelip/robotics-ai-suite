# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

# One instantaneous semantic surface observation in source RGB coordinates.
uint32 observation_id
int32 class_id
string class_name
float32 confidence
float32[4] bbox_xyxy

# Source-mask relationship to the source image boundary.
uint8 IMAGE_CONTAINMENT_UNKNOWN=0
uint8 IMAGE_CONTAINMENT_FULLY_CONTAINED=1
uint8 IMAGE_CONTAINMENT_NEAR_BORDER=2
uint8 IMAGE_CONTAINMENT_CLIPPED=3
uint8 image_containment
int32 image_border_distance_pixels
bool surface_area_too_small

# Source-pixel origin and dimensions shared by all three evidence patches.
# The ROI is the detector-support bounds expanded by a clipped two-pixel halo.
int32 roi_x
int32 roi_y
uint32 roi_width
uint32 roi_height

# support_state_patch is mono8. Each pixel has exactly one state; it is not a
# bitmask, so invalid combinations cannot be represented. State 0 identifies
# halo/context pixels outside detector support.
uint8 OUTSIDE_DETECTOR_SUPPORT=0
uint8 ACCEPTED_MEASURED_DEPTH=1
uint8 MISSING_DEPTH_UNRESOLVED=2
uint8 MISSING_DEPTH_ESTIMATED_DIAGNOSTIC=3
uint8 MEASURED_DEPTH_REJECTED_GRAPH_EROSION=4
uint8 MEASURED_DEPTH_REJECTED_NON_DOMINANT_COMPONENT=5
uint8 MEASURED_DEPTH_REJECTED_LEGACY_POLICY=6
uint8 MEASURED_DEPTH_REJECTED_COMPONENT_TOO_SMALL=7

# rgb_patch: rgb8 source color, including the context halo.
# support_state_patch: mono8 state table above, on the identical ROI.
# accepted_depth_patch: 16UC1 millimeters for ACCEPTED_MEASURED_DEPTH only;
# every other state is encoded as zero.
sensor_msgs/Image rgb_patch
sensor_msgs/Image support_state_patch
sensor_msgs/Image accepted_depth_patch

bool geometry_valid
string geometry_status
uint32 mask_pixel_count
uint32 raw_depth_valid_count
uint32 local_support_count
uint32 accepted_image_area_px2
uint32 rejected_point_count
uint32 missing_depth_count
uint32 component_count
float32 depth_valid_fraction
float32 dominant_component_fraction
float64 visible_surface_area_m2
float64 camera_projected_area_m2
uint32 visible_surface_triangle_count

# Accepted-surface centers in the camera optical frame.
geometry_msgs/Point arithmetic_surface_centroid
geometry_msgs/Point surface_geometric_median
bool surface_geometric_median_converged
uint32 surface_geometric_median_iterations

# Raw measured bounds use every valid measured point in the detector support
# before graph erosion or dominant-component selection. Accepted surface bounds
# use only A and are authoritative for semantic geometry.
bool raw_measured_aabb_valid
geometry_msgs/Point raw_measured_aabb_min
geometry_msgs/Point raw_measured_aabb_max
geometry_msgs/Point raw_measured_aabb_center
geometry_msgs/Point accepted_surface_aabb_min
geometry_msgs/Point accepted_surface_aabb_max
geometry_msgs/Point accepted_surface_aabb_center

# Descending PCA eigenvalues and centroid pose in the camera optical frame.
float64[3] pca_eigenvalues
geometry_msgs/Pose pca_pose
# Legacy combined score is min(normal_observability_score,
# tangent_observability_score).
float32 orientation_confidence
float32 normal_observability_score
float32 tangent_observability_score
bool normal_observable
bool tangent_observable
bool camera_facing_normal_sign_observable
uint8 AXIS_SOURCE_UNKNOWN=0
uint8 AXIS_SOURCE_MEASURED=1
uint8 AXIS_SOURCE_CAMERA_CANONICAL=2
uint8 normal_axis_source
uint8 tangent_axis_source

# PCA-oriented bounds; center may differ from the surface centroid.
geometry_msgs/Pose obb_pose
geometry_msgs/Vector3 obb_size
