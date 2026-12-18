// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_core/multiview_base_geometry.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace semantic_vision
{
namespace
{

bool finite(const cv::Vec3d & value)
{
  return std::isfinite(value[0]) && std::isfinite(value[1]) && std::isfinite(value[2]);
}

bool finite(const cv::Vec4d & value)
{
  return std::isfinite(value[0]) && std::isfinite(value[1]) && std::isfinite(value[2]) &&
         std::isfinite(value[3]);
}

cv::Vec4d normalize_quaternion(const cv::Vec4d & value)
{
  const double norm = cv::norm(value);
  if (!(norm > 0.0) || !std::isfinite(norm)) {
    return cv::Vec4d(0.0, 0.0, 0.0, 1.0);
  }
  return value * (1.0 / norm);
}

cv::Vec4d multiply_quaternions(const cv::Vec4d & first, const cv::Vec4d & second)
{
  return normalize_quaternion(cv::Vec4d(
    first[3] * second[0] + first[0] * second[3] + first[1] * second[2] - first[2] * second[1],
    first[3] * second[1] - first[0] * second[2] + first[1] * second[3] + first[2] * second[0],
    first[3] * second[2] + first[0] * second[1] - first[1] * second[0] + first[2] * second[3],
    first[3] * second[3] - first[0] * second[0] - first[1] * second[1] - first[2] * second[2]));
}

cv::Matx33d quaternion_rotation(const cv::Vec4d & input)
{
  const cv::Vec4d quaternion = normalize_quaternion(input);
  const double x = quaternion[0];
  const double y = quaternion[1];
  const double z = quaternion[2];
  const double w = quaternion[3];
  return cv::Matx33d(
    1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w),
    2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w),
    2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y));
}

cv::Vec4d rotation_quaternion(const cv::Matx33d & rotation)
{
  cv::Vec4d quaternion;
  const double trace = rotation(0, 0) + rotation(1, 1) + rotation(2, 2);
  if (trace > 0.0) {
    const double scale = 2.0 * std::sqrt(trace + 1.0);
    quaternion = cv::Vec4d(
      (rotation(2, 1) - rotation(1, 2)) / scale, (rotation(0, 2) - rotation(2, 0)) / scale,
      (rotation(1, 0) - rotation(0, 1)) / scale, 0.25 * scale);
  } else if (rotation(0, 0) > rotation(1, 1) && rotation(0, 0) > rotation(2, 2)) {
    const double scale = 2.0 * std::sqrt(1.0 + rotation(0, 0) - rotation(1, 1) - rotation(2, 2));
    quaternion = cv::Vec4d(
      0.25 * scale, (rotation(0, 1) + rotation(1, 0)) / scale,
      (rotation(0, 2) + rotation(2, 0)) / scale, (rotation(2, 1) - rotation(1, 2)) / scale);
  } else if (rotation(1, 1) > rotation(2, 2)) {
    const double scale = 2.0 * std::sqrt(1.0 + rotation(1, 1) - rotation(0, 0) - rotation(2, 2));
    quaternion = cv::Vec4d(
      (rotation(0, 1) + rotation(1, 0)) / scale, 0.25 * scale,
      (rotation(1, 2) + rotation(2, 1)) / scale, (rotation(0, 2) - rotation(2, 0)) / scale);
  } else {
    const double scale = 2.0 * std::sqrt(1.0 + rotation(2, 2) - rotation(0, 0) - rotation(1, 1));
    quaternion = cv::Vec4d(
      (rotation(0, 2) + rotation(2, 0)) / scale, (rotation(1, 2) + rotation(2, 1)) / scale,
      0.25 * scale, (rotation(1, 0) - rotation(0, 1)) / scale);
  }
  return normalize_quaternion(quaternion);
}

Status validate_source(const SourceFrameSemanticSurflet & source)
{
  if (source.identity.camera_id.empty() || source.optical_frame_id.empty()) {
    return Status::error(
      StatusCode::kInvalidArgument, "surflet camera and optical frame identities are required");
  }
  if (!source.geometry_valid) {
    return Status::error(StatusCode::kInvalidArgument, "surflet geometry is invalid");
  }
  if (
    !finite(source.arithmetic_centroid) || !finite(source.geometric_median) ||
    !finite(source.pca_pose.position) || !finite(source.pca_pose.orientation) ||
    !finite(source.obb.pose.position) || !finite(source.obb.pose.orientation) ||
    !finite(source.accepted_aabb.minimum) || !finite(source.accepted_aabb.maximum) ||
    !finite(source.obb.size)) {
    return Status::error(StatusCode::kInvalidArgument, "surflet geometry must be finite");
  }
  for (int axis = 0; axis < 3; ++axis) {
    if (source.accepted_aabb.minimum[axis] > source.accepted_aabb.maximum[axis]) {
      return Status::error(StatusCode::kInvalidArgument, "surflet AABB is inverted");
    }
    if (source.obb.size[axis] < 0.0) {
      return Status::error(StatusCode::kInvalidArgument, "surflet OBB size is negative");
    }
  }
  for (const SurfletPointSample & sample : source.accepted_points) {
    if (!finite(sample.position)) {
      return Status::error(StatusCode::kInvalidArgument, "surflet point is not finite");
    }
  }
  return Status::ok();
}

}  // namespace

cv::Vec3d transform_point(const RigidTransform3d & transform, const cv::Vec3d & point)
{
  return transform.rotation * point + transform.translation;
}

Pose3d transform_pose(const RigidTransform3d & transform, const Pose3d & pose)
{
  Pose3d output;
  output.position = transform_point(transform, pose.position);
  output.orientation = multiply_quaternions(
    rotation_quaternion(transform.rotation), normalize_quaternion(pose.orientation));
  return output;
}

std::array<cv::Vec3d, 8> axis_aligned_box_corners(const AxisAlignedBox3d & box)
{
  std::array<cv::Vec3d, 8> output;
  for (int index = 0; index < 8; ++index) {
    output[static_cast<std::size_t>(index)] = cv::Vec3d(
      (index & 1) == 0 ? box.minimum[0] : box.maximum[0],
      (index & 2) == 0 ? box.minimum[1] : box.maximum[1],
      (index & 4) == 0 ? box.minimum[2] : box.maximum[2]);
  }
  return output;
}

std::array<cv::Vec3d, 8> oriented_box_corners(const OrientedBox3d & box)
{
  const cv::Matx33d rotation = quaternion_rotation(box.pose.orientation);
  const cv::Vec3d half_size = 0.5 * box.size;
  std::array<cv::Vec3d, 8> output;
  for (int index = 0; index < 8; ++index) {
    const cv::Vec3d local(
      (index & 1) == 0 ? -half_size[0] : half_size[0],
      (index & 2) == 0 ? -half_size[1] : half_size[1],
      (index & 4) == 0 ? -half_size[2] : half_size[2]);
    output[static_cast<std::size_t>(index)] = rotation * local + box.pose.position;
  }
  return output;
}

Status newest_accepted_timestamp(
  const std::vector<std::int64_t> & source_stamps_ns, std::int64_t & output)
{
  output = 0;
  if (
    source_stamps_ns.empty() || std::any_of(
                                  source_stamps_ns.begin(), source_stamps_ns.end(),
                                  [](std::int64_t stamp) { return stamp < 0; })) {
    return Status::error(
      StatusCode::kInvalidArgument,
      "accepted source timestamps must be non-negative and non-empty");
  }
  output = *std::max_element(source_stamps_ns.begin(), source_stamps_ns.end());
  return Status::ok();
}

Status transform_base_frame_semantic_surflet(
  const SourceFrameSemanticSurflet & source, const RigidTransform3d & base_from_source,
  const std::string & base_frame_id, BaseFrameSemanticSurflet & output)
{
  const Status source_status = validate_source(source);
  if (!source_status.is_ok()) {
    return source_status;
  }
  if (base_frame_id.empty() || !finite(base_from_source.translation)) {
    return Status::error(
      StatusCode::kInvalidArgument, "base frame and finite transform are required");
  }

  output = BaseFrameSemanticSurflet();
  output.identity = source.identity;
  output.class_id = source.class_id;
  output.class_name = source.class_name;
  output.confidence = source.confidence;
  output.geometry_valid = true;
  output.source_optical_frame_id = source.optical_frame_id;
  output.base_frame_id = base_frame_id;
  output.calibration_sha256 = source.calibration_sha256;
  output.calibration_epoch = source.calibration_epoch;
  output.accepted_points = source.accepted_points;
  for (SurfletPointSample & sample : output.accepted_points) {
    sample.position = transform_point(base_from_source, sample.position);
  }
  output.arithmetic_centroid = transform_point(base_from_source, source.arithmetic_centroid);
  output.geometric_median = transform_point(base_from_source, source.geometric_median);
  output.pca_pose = transform_pose(base_from_source, source.pca_pose);
  output.obb = source.obb;
  output.obb.pose = transform_pose(base_from_source, source.obb.pose);

  const std::array<cv::Vec3d, 8> source_corners = axis_aligned_box_corners(source.accepted_aabb);
  const double infinity = std::numeric_limits<double>::infinity();
  output.enclosing_aabb.minimum = cv::Vec3d(infinity, infinity, infinity);
  output.enclosing_aabb.maximum = cv::Vec3d(-infinity, -infinity, -infinity);
  for (const cv::Vec3d & source_corner : source_corners) {
    const cv::Vec3d corner = transform_point(base_from_source, source_corner);
    for (int axis = 0; axis < 3; ++axis) {
      output.enclosing_aabb.minimum[axis] =
        std::min(output.enclosing_aabb.minimum[axis], corner[axis]);
      output.enclosing_aabb.maximum[axis] =
        std::max(output.enclosing_aabb.maximum[axis], corner[axis]);
    }
  }
  return Status::ok();
}

}  // namespace semantic_vision
