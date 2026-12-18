// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <opencv2/core.hpp>
#include <vector>

#include "semantic_vision_core/semantic_surflet_frame.h"

namespace
{

semantic_vision::SemanticSurfletFrame estimate(const std::vector<cv::Vec3d> & points)
{
  semantic_vision::SurfletPointMoments moments;
  EXPECT_TRUE(semantic_vision::accumulate_unweighted_point_moments(points, moments).is_ok());
  semantic_vision::SemanticSurfletFrame frame;
  EXPECT_TRUE(semantic_vision::estimate_semantic_surflet_frame(
                points, moments, cv::Vec3d(0.0, 0.0, 0.0),
                semantic_vision::SemanticSurfletFrameConfig(), frame)
                .is_ok());
  return frame;
}

void expect_right_handed_orthonormal(const semantic_vision::SemanticSurfletFrame & frame)
{
  const cv::Vec3d first(frame.axes(0, 0), frame.axes(1, 0), frame.axes(2, 0));
  const cv::Vec3d second(frame.axes(0, 1), frame.axes(1, 1), frame.axes(2, 1));
  const cv::Vec3d third(frame.axes(0, 2), frame.axes(1, 2), frame.axes(2, 2));
  EXPECT_NEAR(cv::norm(first), 1.0, 1.0e-12);
  EXPECT_NEAR(cv::norm(second), 1.0, 1.0e-12);
  EXPECT_NEAR(cv::norm(third), 1.0, 1.0e-12);
  EXPECT_NEAR(first.dot(second), 0.0, 1.0e-12);
  EXPECT_NEAR(first.dot(third), 0.0, 1.0e-12);
  EXPECT_NEAR(second.dot(third), 0.0, 1.0e-12);
  EXPECT_NEAR(first.cross(second).dot(third), 1.0, 1.0e-12);
  EXPECT_NEAR(cv::determinant(frame.axes), 1.0, 1.0e-12);
}

}  // namespace

TEST(SemanticSurfletFrameTest, AccumulatesWeightedAndUnweightedMoments)
{
  const std::vector<cv::Vec3d> points{
    cv::Vec3d(0.0, 0.0, 0.0),
    cv::Vec3d(2.0, 0.0, 0.0),
  };
  semantic_vision::SurfletPointMoments unweighted;
  semantic_vision::SurfletPointMoments weighted;

  ASSERT_TRUE(semantic_vision::accumulate_unweighted_point_moments(points, unweighted).is_ok());
  ASSERT_TRUE(semantic_vision::accumulate_weighted_point_moments(
                points, std::vector<double>{3.0, 1.0}, weighted)
                .is_ok());

  EXPECT_DOUBLE_EQ(unweighted.center[0], 1.0);
  EXPECT_DOUBLE_EQ(unweighted.covariance(0, 0), 1.0);
  EXPECT_DOUBLE_EQ(weighted.center[0], 0.5);
  EXPECT_DOUBLE_EQ(weighted.covariance(0, 0), 0.75);
}

TEST(SemanticSurfletFrameTest, PlanarSquareHasMeasuredNormal)
{
  const std::vector<cv::Vec3d> points{
    cv::Vec3d(-1.0, -1.0, 2.0),
    cv::Vec3d(1.0, -1.0, 2.0),
    cv::Vec3d(-1.0, 1.0, 2.0),
    cv::Vec3d(1.0, 1.0, 2.0),
  };

  const semantic_vision::SemanticSurfletFrame frame = estimate(points);

  EXPECT_TRUE(frame.normal_observable);
  EXPECT_FALSE(frame.tangent_observable);
  EXPECT_TRUE(frame.camera_facing_normal_sign_observable);
  EXPECT_EQ(frame.normal_axis_source, semantic_vision::SurfletAxisSource::kMeasured);
  EXPECT_EQ(frame.tangent_axis_source, semantic_vision::SurfletAxisSource::kCameraCanonical);
  expect_right_handed_orthonormal(frame);
}

TEST(SemanticSurfletFrameTest, ElongatedRectangleHasMeasuredTangent)
{
  const std::vector<cv::Vec3d> points{
    cv::Vec3d(-1.0, -0.5, 2.0),
    cv::Vec3d(1.0, -0.5, 2.0),
    cv::Vec3d(-1.0, 0.5, 2.0),
    cv::Vec3d(1.0, 0.5, 2.0),
  };

  const semantic_vision::SemanticSurfletFrame frame = estimate(points);

  EXPECT_TRUE(frame.normal_observable);
  EXPECT_TRUE(frame.tangent_observable);
  EXPECT_GT(frame.tangent_observability_score, 0.08);
  EXPECT_EQ(frame.tangent_axis_source, semantic_vision::SurfletAxisSource::kMeasured);
  expect_right_handed_orthonormal(frame);
}

TEST(SemanticSurfletFrameTest, LineLikeSupportReportsNoMeasuredFrame)
{
  const std::vector<cv::Vec3d> points{
    cv::Vec3d(-2.0, 0.0, 2.0),
    cv::Vec3d(-1.0, 0.0, 2.0),
    cv::Vec3d(1.0, 0.0, 2.0),
    cv::Vec3d(2.0, 0.0, 2.0),
  };

  const semantic_vision::SemanticSurfletFrame frame = estimate(points);

  EXPECT_FALSE(frame.normal_observable);
  EXPECT_FALSE(frame.tangent_observable);
  EXPECT_EQ(frame.normal_axis_source, semantic_vision::SurfletAxisSource::kCameraCanonical);
  EXPECT_EQ(frame.tangent_axis_source, semantic_vision::SurfletAxisSource::kCameraCanonical);
  expect_right_handed_orthonormal(frame);
}

TEST(SemanticSurfletFrameTest, IsotropicSupportUsesCanonicalSources)
{
  std::vector<cv::Vec3d> points;
  for (const double x : {-1.0, 1.0}) {
    for (const double y : {-1.0, 1.0}) {
      for (const double z : {1.0, 3.0}) {
        points.emplace_back(x, y, z);
      }
    }
  }

  const semantic_vision::SemanticSurfletFrame frame = estimate(points);

  EXPECT_FALSE(frame.normal_observable);
  EXPECT_FALSE(frame.tangent_observable);
  EXPECT_DOUBLE_EQ(frame.normal_observability_score, 0.0);
  EXPECT_DOUBLE_EQ(frame.tangent_observability_score, 0.0);
  expect_right_handed_orthonormal(frame);
}

TEST(SemanticSurfletFrameTest, MarksWeakCameraFacingNormalSign)
{
  const std::vector<cv::Vec3d> points{
    cv::Vec3d(0.01, -1.0, 1.0),
    cv::Vec3d(0.01, 1.0, 1.0),
    cv::Vec3d(0.01, -1.0, 3.0),
    cv::Vec3d(0.01, 1.0, 3.0),
  };

  const semantic_vision::SemanticSurfletFrame frame = estimate(points);

  EXPECT_TRUE(frame.normal_observable);
  EXPECT_FALSE(frame.camera_facing_normal_sign_observable);
  expect_right_handed_orthonormal(frame);
}
