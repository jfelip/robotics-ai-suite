// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__MULTIVIEW_BASE_GEOMETRY_H_
#define SEMANTIC_VISION_CORE__MULTIVIEW_BASE_GEOMETRY_H_

#include <array>
#include <cstdint>
#include <opencv2/core.hpp>
#include <string>
#include <vector>

#include "semantic_vision_core/status.h"

namespace semantic_vision
{

struct MultiviewSurfletIdentity
{
  std::uint64_t cohort_id = 0U;
  std::string camera_id;
  std::uint32_t observation_id = 0U;
  std::int64_t source_stamp_ns = 0;
};

struct RigidTransform3d
{
  cv::Matx33d rotation = cv::Matx33d::eye();
  cv::Vec3d translation{0.0, 0.0, 0.0};
};

struct Pose3d
{
  cv::Vec3d position{0.0, 0.0, 0.0};
  // Quaternion order is x, y, z, w.
  cv::Vec4d orientation{0.0, 0.0, 0.0, 1.0};
};

struct AxisAlignedBox3d
{
  cv::Vec3d minimum{0.0, 0.0, 0.0};
  cv::Vec3d maximum{0.0, 0.0, 0.0};
};

struct OrientedBox3d
{
  Pose3d pose;
  cv::Vec3d size{0.0, 0.0, 0.0};
};

struct SurfletPointSample
{
  cv::Vec3d position{0.0, 0.0, 0.0};
  std::uint32_t source_column = 0U;
  std::uint32_t source_row = 0U;
  cv::Vec3b rgb{0U, 0U, 0U};
};

struct SourceFrameSemanticSurflet
{
  MultiviewSurfletIdentity identity;
  int class_id = -1;
  std::string class_name;
  float confidence = 0.0F;
  bool geometry_valid = false;
  std::string optical_frame_id;
  std::string calibration_sha256;
  std::uint64_t calibration_epoch = 0U;
  std::vector<SurfletPointSample> accepted_points;
  cv::Vec3d arithmetic_centroid{0.0, 0.0, 0.0};
  cv::Vec3d geometric_median{0.0, 0.0, 0.0};
  Pose3d pca_pose;
  AxisAlignedBox3d accepted_aabb;
  OrientedBox3d obb;
};

struct BaseFrameSemanticSurflet
{
  MultiviewSurfletIdentity identity;
  int class_id = -1;
  std::string class_name;
  float confidence = 0.0F;
  bool geometry_valid = false;
  std::string source_optical_frame_id;
  std::string base_frame_id;
  std::string calibration_sha256;
  std::uint64_t calibration_epoch = 0U;
  std::vector<SurfletPointSample> accepted_points;
  cv::Vec3d arithmetic_centroid{0.0, 0.0, 0.0};
  cv::Vec3d geometric_median{0.0, 0.0, 0.0};
  Pose3d pca_pose;
  AxisAlignedBox3d enclosing_aabb;
  OrientedBox3d obb;
};

cv::Vec3d transform_point(const RigidTransform3d & transform, const cv::Vec3d & point);

Pose3d transform_pose(const RigidTransform3d & transform, const Pose3d & pose);

std::array<cv::Vec3d, 8> axis_aligned_box_corners(const AxisAlignedBox3d & box);

std::array<cv::Vec3d, 8> oriented_box_corners(const OrientedBox3d & box);

Status newest_accepted_timestamp(
  const std::vector<std::int64_t> & source_stamps_ns, std::int64_t & output);

Status transform_base_frame_semantic_surflet(
  const SourceFrameSemanticSurflet & source, const RigidTransform3d & base_from_source,
  const std::string & base_frame_id, BaseFrameSemanticSurflet & output);

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__MULTIVIEW_BASE_GEOMETRY_H_
