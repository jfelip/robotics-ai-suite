// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cmath>
#include <opencv2/core.hpp>

#include "semantic_vision_core/semantic_surflet_visual_geometry.h"

namespace semantic_vision
{
namespace
{

TEST(SemanticSurfletVisualGeometryTest, BuildsEveryStrideOneCellTriangle)
{
  const cv::Mat depth(3, 3, CV_32FC1, cv::Scalar(1.0F));
  DepthContinuityPolicy continuity;

  const std::vector<PixelTriangle> triangles =
    SemanticSurfletVisualGeometry::surface_triangles(depth, continuity);

  ASSERT_EQ(triangles.size(), 8U);
  EXPECT_EQ(triangles.front().vertices[0].column, 0);
  EXPECT_EQ(triangles.front().vertices[0].row, 0);
  EXPECT_EQ(triangles.front().vertices[1].column, 1);
  EXPECT_EQ(triangles.front().vertices[2].row, 1);
}

TEST(SemanticSurfletVisualGeometryTest, RejectsDiscontinuousTriangles)
{
  cv::Mat depth(2, 2, CV_32FC1, cv::Scalar(1.0F));
  depth.at<float>(0, 1) = 2.0F;
  DepthContinuityPolicy continuity;
  continuity.absolute_floor_m = 0.01;
  continuity.inverse_depth_jump_m_inv = 0.0;

  const std::vector<PixelTriangle> triangles =
    SemanticSurfletVisualGeometry::surface_triangles(depth, continuity);

  EXPECT_TRUE(triangles.empty());
}

TEST(SemanticSurfletVisualGeometryTest, BuildsContinuousCoarseCells)
{
  const cv::Mat depth(5, 5, CV_32FC1, cv::Scalar(1.0F));
  DepthContinuityPolicy continuity;

  const std::vector<PixelTriangle> triangles =
    SemanticSurfletVisualGeometry::surface_triangles(depth, continuity, 2);

  ASSERT_EQ(triangles.size(), 8U);
  EXPECT_EQ(triangles.front().vertices[0].column, 0);
  EXPECT_EQ(triangles.front().vertices[0].row, 0);
  EXPECT_EQ(triangles.front().vertices[1].column, 2);
  EXPECT_EQ(triangles.front().vertices[2].row, 2);
}

}  // namespace
}  // namespace semantic_vision
