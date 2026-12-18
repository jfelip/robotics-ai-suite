// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__SEMANTIC_SURFLET_FRAME_H_
#define SEMANTIC_VISION_CORE__SEMANTIC_SURFLET_FRAME_H_

#include <cstdint>
#include <opencv2/core.hpp>
#include <vector>

#include "semantic_vision_core/status.h"

namespace semantic_vision
{

enum class SurfletAxisSource : std::uint8_t
{
  kUnknown = 0,
  kMeasured = 1,
  kCameraCanonical = 2,
};

struct SurfletPointMoments
{
  cv::Vec3d center{0.0, 0.0, 0.0};
  cv::Matx33d covariance = cv::Matx33d::zeros();
  double total_weight = 0.0;
};

Status accumulate_unweighted_point_moments(
  const std::vector<cv::Vec3d> & points, SurfletPointMoments & output);

Status accumulate_weighted_point_moments(
  const std::vector<cv::Vec3d> & points, const std::vector<double> & weights,
  SurfletPointMoments & output);

struct SemanticSurfletFrameConfig
{
  double eigenvalue_denominator_epsilon = 1.0e-15;
  double normal_observability_threshold = 0.08;
  double tangent_observability_threshold = 0.08;
  double weak_camera_facing_dot_threshold = 0.05;
  double tangent_reference_minimum_norm = 0.25;

  Status validate() const;
};

struct SemanticSurfletFrame
{
  cv::Vec3d eigenvalues{0.0, 0.0, 0.0};
  cv::Matx33d axes = cv::Matx33d::eye();
  double normal_observability_score = 0.0;
  double tangent_observability_score = 0.0;
  bool normal_observable = false;
  bool tangent_observable = false;
  bool camera_facing_normal_sign_observable = false;
  SurfletAxisSource normal_axis_source = SurfletAxisSource::kUnknown;
  SurfletAxisSource tangent_axis_source = SurfletAxisSource::kUnknown;
  cv::Vec3d obb_center{0.0, 0.0, 0.0};
  cv::Vec3d obb_size{0.0, 0.0, 0.0};
};

Status estimate_semantic_surflet_frame(
  const std::vector<cv::Vec3d> & points, const SurfletPointMoments & moments,
  const cv::Vec3d & camera_position, const SemanticSurfletFrameConfig & config,
  SemanticSurfletFrame & output);

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__SEMANTIC_SURFLET_FRAME_H_
