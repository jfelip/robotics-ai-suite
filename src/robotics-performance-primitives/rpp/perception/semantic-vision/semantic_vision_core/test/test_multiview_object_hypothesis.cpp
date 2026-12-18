// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "semantic_vision_core/multiview_object_hypothesis.h"

namespace semantic_vision
{
namespace
{

SurfletPointSample point(
  double x, double y, double z, std::uint32_t column = 0U, std::uint32_t row = 0U)
{
  SurfletPointSample sample;
  sample.position = cv::Vec3d(x, y, z);
  sample.source_column = column;
  sample.source_row = row;
  sample.rgb = cv::Vec3b(
    static_cast<unsigned char>(column), static_cast<unsigned char>(row),
    static_cast<unsigned char>(column + row));
  return sample;
}

BaseFrameSemanticSurflet surflet(
  const std::string & camera_id, std::uint32_t observation_id,
  const std::vector<SurfletPointSample> & points)
{
  BaseFrameSemanticSurflet value;
  value.identity.cohort_id = 17U;
  value.identity.camera_id = camera_id;
  value.identity.observation_id = observation_id;
  value.class_id = 4;
  value.class_name = "cup";
  value.geometry_valid = true;
  value.accepted_points = points;
  return value;
}

MultiviewObjectHypothesis build(
  const std::vector<BaseFrameSemanticSurflet> & surflets, const std::vector<std::size_t> & members,
  bool ambiguous = false, bool unresolved = false)
{
  MultiviewObjectHypothesis output;
  const Status status = build_multiview_object_hypothesis(
    surflets, members, 0x1234U, "cup-1234", ambiguous, unresolved, output);
  EXPECT_TRUE(status.is_ok()) << status.message();
  return output;
}

void expect_vector_near(
  const cv::Vec3d & first, const cv::Vec3d & second, double tolerance = 1.0e-10)
{
  for (int axis = 0; axis < 3; ++axis) {
    EXPECT_NEAR(first[axis], second[axis], tolerance);
  }
}

void expect_frame(const cv::Matx33d & frame)
{
  const cv::Matx33d identity = frame.t() * frame;
  for (int row = 0; row < 3; ++row) {
    for (int column_index = 0; column_index < 3; ++column_index) {
      EXPECT_NEAR(identity(row, column_index), row == column_index ? 1.0 : 0.0, 1.0e-10);
    }
  }
  EXPECT_NEAR(cv::determinant(frame), 1.0, 1.0e-10);
}

TEST(MultiviewObjectHypothesis, ConservesPointAndMemberProvenance)
{
  const std::vector<BaseFrameSemanticSurflet> surflets{
    surflet("camera_b", 8U, {point(0.0, 0.0, 0.0, 3U, 4U)}),
    surflet("camera_a", 9U, {point(1.0, 2.0, 3.0, 5U, 6U), point(4.0, 5.0, 6.0, 7U, 8U)}),
  };

  const MultiviewObjectHypothesis output = build(surflets, {0U, 1U});

  ASSERT_EQ(output.member_indices.size(), 2U);
  EXPECT_EQ(output.member_indices[0], 0U);
  EXPECT_EQ(output.member_indices[1], 1U);
  ASSERT_EQ(output.member_identities.size(), 2U);
  EXPECT_EQ(output.member_identities[0].camera_id, "camera_a");
  EXPECT_EQ(output.member_identities[1].camera_id, "camera_b");
  ASSERT_EQ(output.contributions.size(), 2U);
  EXPECT_EQ(output.contributions[0].point_count, 1U);
  EXPECT_EQ(output.contributions[1].point_count, 2U);
  ASSERT_EQ(output.pooled_points.size(), 3U);
  EXPECT_EQ(output.pooled_points[0].member_index, 0U);
  EXPECT_EQ(output.pooled_points[0].member_identity.observation_id, 8U);
  EXPECT_EQ(output.pooled_points[0].sample.source_column, 3U);
  EXPECT_EQ(output.pooled_points[1].member_index, 1U);
  EXPECT_EQ(output.pooled_points[1].member_identity.observation_id, 9U);
  EXPECT_EQ(output.pooled_points[2].sample.source_row, 8U);
}

TEST(MultiviewObjectHypothesis, BalancesMembersDespiteUnequalPointCounts)
{
  const std::vector<BaseFrameSemanticSurflet> surflets{
    surflet("camera_a", 1U, {point(0.0, 0.0, 0.0)}),
    surflet("camera_b", 2U, {point(10.0, 0.0, 0.0), point(10.0, 0.0, 0.0), point(10.0, 0.0, 0.0)}),
  };

  const MultiviewObjectHypothesis output = build(surflets, {0U, 1U});

  expect_vector_near(output.arithmetic_centroid, cv::Vec3d(5.0, 0.0, 0.0));
  EXPECT_NEAR(output.camera_balanced_covariance(0, 0), 25.0, 1.0e-12);
  EXPECT_NEAR(output.camera_balanced_covariance(1, 1), 0.0, 1.0e-12);
  EXPECT_NEAR(output.weighted_geometric_median[0], 5.0, 1.0e-10);
}

TEST(MultiviewObjectHypothesis, ComputesExactPointAabb)
{
  const std::vector<BaseFrameSemanticSurflet> surflets{
    surflet("camera_a", 1U, {point(-2.0, 4.0, 1.0), point(3.0, -5.0, 7.0)}),
    surflet("camera_b", 2U, {point(1.0, 2.0, -6.0)}),
  };

  const MultiviewObjectHypothesis output = build(surflets, {0U, 1U});

  expect_vector_near(output.exact_aabb.minimum, cv::Vec3d(-2.0, -5.0, -6.0));
  expect_vector_near(output.exact_aabb.maximum, cv::Vec3d(3.0, 4.0, 7.0));
}

TEST(MultiviewObjectHypothesis, ProducesRightHandedOrthonormalFrames)
{
  const std::vector<BaseFrameSemanticSurflet> surflets{
    surflet("camera_a", 1U, {point(-3.0, -1.0, -0.2), point(4.0, 0.5, 0.3), point(1.0, 2.0, -0.4)}),
    surflet("camera_b", 2U, {point(-1.0, 0.2, 1.3), point(2.0, -1.5, -0.7), point(0.4, 0.7, 0.8)}),
  };

  const MultiviewObjectHypothesis output = build(surflets, {0U, 1U});

  EXPECT_EQ(output.state, MultiviewObjectHypothesisState::VALID_MEASURED);
  expect_frame(output.visible_surface_principal_frame);
  expect_frame(output.base_aligned_object_frame);
  EXPECT_DOUBLE_EQ(output.base_aligned_object_frame(0, 2), 0.0);
  EXPECT_DOUBLE_EQ(output.base_aligned_object_frame(1, 2), 0.0);
  EXPECT_DOUBLE_EQ(output.base_aligned_object_frame(2, 2), 1.0);
  EXPECT_GE(output.base_aligned_object_frame(0, 0), 0.0);
}

TEST(MultiviewObjectHypothesis, IsInvariantToSurfletPermutation)
{
  const BaseFrameSemanticSurflet first =
    surflet("camera_a", 1U, {point(-3.0, -1.0, 0.2), point(4.0, 0.5, 0.4), point(1.0, 2.0, -0.7)});
  const BaseFrameSemanticSurflet second = surflet(
    "camera_b", 2U,
    {point(-1.0, 0.2, 1.4), point(2.0, -1.5, -0.9), point(0.4, 0.7, 0.6), point(1.2, 0.8, -0.1)});

  const MultiviewObjectHypothesis forward = build({first, second}, {0U, 1U});
  const MultiviewObjectHypothesis reverse = build({second, first}, {0U, 1U});

  expect_vector_near(forward.arithmetic_centroid, reverse.arithmetic_centroid);
  expect_vector_near(forward.weighted_geometric_median, reverse.weighted_geometric_median);
  expect_vector_near(forward.covariance_eigenvalues, reverse.covariance_eigenvalues);
  EXPECT_LT(
    cv::norm(forward.visible_surface_principal_frame - reverse.visible_surface_principal_frame),
    1.0e-10);
  EXPECT_LT(
    cv::norm(forward.base_aligned_object_frame - reverse.base_aligned_object_frame), 1.0e-10);
  expect_vector_near(forward.pca_obb.size, reverse.pca_obb.size);
}

TEST(MultiviewObjectHypothesis, UsesCanonicalFrameForLineDegeneracy)
{
  const std::vector<BaseFrameSemanticSurflet> surflets{
    surflet("camera_a", 1U, {point(-2.0, 0.0, 0.0), point(0.0, 0.0, 0.0)}),
    surflet("camera_b", 2U, {point(1.0, 0.0, 0.0), point(3.0, 0.0, 0.0)}),
  };

  const MultiviewObjectHypothesis output = build(surflets, {0U, 1U});

  EXPECT_EQ(output.state, MultiviewObjectHypothesisState::CANONICAL_FALLBACK);
  EXPECT_TRUE(output.geometry_degenerate);
  EXPECT_TRUE(output.canonical_fallback_used);
  expect_frame(output.visible_surface_principal_frame);
  expect_frame(output.base_aligned_object_frame);
  EXPECT_EQ(output.base_aligned_object_frame, cv::Matx33d::eye());
}

TEST(MultiviewObjectHypothesis, ReportsAmbiguousAssociation)
{
  const std::vector<BaseFrameSemanticSurflet> surflets{
    surflet("camera_a", 1U, {point(0.0, 0.0, 0.0), point(1.0, 0.0, 0.0), point(0.0, 1.0, 0.0)}),
  };

  const MultiviewObjectHypothesis output = build(surflets, {0U}, true, false);

  EXPECT_EQ(output.state, MultiviewObjectHypothesisState::AMBIGUOUS_ASSOCIATION);
  EXPECT_TRUE(output.association_ambiguous);
  EXPECT_TRUE(output.geometry_valid);
}

}  // namespace
}  // namespace semantic_vision
