// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__MULTIVIEW_OBJECT_HYPOTHESIS_H_
#define SEMANTIC_VISION_CORE__MULTIVIEW_OBJECT_HYPOTHESIS_H_

#include <cstddef>
#include <cstdint>
#include <opencv2/core.hpp>
#include <string>
#include <vector>

#include "semantic_vision_core/multiview_base_geometry.h"
#include "semantic_vision_core/status.h"

namespace semantic_vision
{

enum class MultiviewObjectHypothesisState : std::uint8_t
{
  VALID_MEASURED = 0,
  VALID_PARTIAL,
  CANONICAL_FALLBACK,
  IDENTITY_UNRESOLVED,
  AMBIGUOUS_ASSOCIATION,
  INSUFFICIENT_GEOMETRY,
};

struct MultiviewHypothesisPoint
{
  std::size_t member_index = 0U;
  MultiviewSurfletIdentity member_identity;
  SurfletPointSample sample;
};

struct MultiviewHypothesisContribution
{
  std::size_t member_index = 0U;
  MultiviewSurfletIdentity member_identity;
  std::size_t point_count = 0U;
};

struct MultiviewObjectHypothesis
{
  MultiviewObjectHypothesisState state = MultiviewObjectHypothesisState::INSUFFICIENT_GEOMETRY;
  std::vector<std::size_t> member_indices;
  std::vector<MultiviewSurfletIdentity> member_identities;
  int class_id = -1;
  std::string class_name;
  std::uint64_t hypothesis_hash = 0U;
  std::string hypothesis_label;
  bool association_ambiguous = false;
  bool identity_unresolved = false;

  std::vector<MultiviewHypothesisPoint> pooled_points;
  std::vector<MultiviewHypothesisContribution> contributions;
  cv::Vec3d arithmetic_centroid{0.0, 0.0, 0.0};
  cv::Vec3d weighted_geometric_median{0.0, 0.0, 0.0};
  bool weighted_geometric_median_converged = false;
  std::size_t weighted_geometric_median_iterations = 0U;
  AxisAlignedBox3d exact_aabb;
  cv::Matx33d camera_balanced_covariance = cv::Matx33d::zeros();
  cv::Vec3d covariance_eigenvalues{0.0, 0.0, 0.0};
  cv::Matx33d visible_surface_principal_frame = cv::Matx33d::eye();
  cv::Matx33d base_aligned_object_frame = cv::Matx33d::eye();
  OrientedBox3d pca_obb;

  bool geometry_valid = false;
  bool covariance_valid = false;
  bool principal_frame_valid = false;
  bool base_aligned_frame_valid = false;
  bool geometry_degenerate = true;
  bool canonical_fallback_used = true;
};

Status build_multiview_object_hypothesis(
  const std::vector<BaseFrameSemanticSurflet> & surflets,
  const std::vector<std::size_t> & sorted_member_indices, std::uint64_t hypothesis_hash,
  const std::string & hypothesis_label, bool association_ambiguous, bool identity_unresolved,
  MultiviewObjectHypothesis & output);

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__MULTIVIEW_OBJECT_HYPOTHESIS_H_
