// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cmath>

#include "semantic_vision_core/multiview_base_geometry.h"

namespace
{

semantic_vision::SourceFrameSemanticSurflet source_surflet()
{
  semantic_vision::SourceFrameSemanticSurflet source;
  source.identity.cohort_id = 42U;
  source.identity.camera_id = "front_yp";
  source.identity.observation_id = 7U;
  source.class_id = 46;
  source.class_name = "banana";
  source.geometry_valid = true;
  source.optical_frame_id = "front_yp_color_optical_frame";
  source.accepted_aabb.minimum = cv::Vec3d(1.0, 2.0, 3.0);
  source.accepted_aabb.maximum = cv::Vec3d(2.0, 4.0, 6.0);
  source.arithmetic_centroid = cv::Vec3d(1.5, 3.0, 4.5);
  source.geometric_median = cv::Vec3d(1.4, 2.9, 4.4);
  source.pca_pose.position = source.arithmetic_centroid;
  source.obb.pose.position = cv::Vec3d(1.6, 3.1, 4.6);
  source.obb.size = cv::Vec3d(0.2, 0.4, 0.6);
  semantic_vision::SurfletPointSample point;
  point.position = cv::Vec3d(1.25, 2.5, 3.75);
  point.source_column = 321U;
  point.source_row = 123U;
  point.rgb = cv::Vec3b(10U, 20U, 30U);
  source.accepted_points.push_back(point);
  return source;
}

semantic_vision::RigidTransform3d quarter_turn_transform()
{
  semantic_vision::RigidTransform3d transform;
  transform.rotation = cv::Matx33d(0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0);
  transform.translation = cv::Vec3d(10.0, 20.0, 30.0);
  return transform;
}

TEST(MultiviewBaseGeometry, PreservesIdentityPointPixelsAndObbDimensions)
{
  const auto source = source_surflet();
  semantic_vision::BaseFrameSemanticSurflet output;
  const semantic_vision::Status status = semantic_vision::transform_base_frame_semantic_surflet(
    source, quarter_turn_transform(), "robot_base", output);

  ASSERT_TRUE(status.is_ok()) << status.message();
  EXPECT_EQ(output.identity.cohort_id, 42U);
  EXPECT_EQ(output.identity.camera_id, "front_yp");
  EXPECT_EQ(output.identity.observation_id, 7U);
  ASSERT_EQ(output.accepted_points.size(), 1U);
  EXPECT_EQ(output.accepted_points[0].source_column, 321U);
  EXPECT_EQ(output.accepted_points[0].source_row, 123U);
  EXPECT_EQ(output.accepted_points[0].rgb, cv::Vec3b(10U, 20U, 30U));
  EXPECT_EQ(output.obb.size, source.obb.size);
  EXPECT_NEAR(output.accepted_points[0].position[0], 7.5, 1.0e-12);
  EXPECT_NEAR(output.accepted_points[0].position[1], 21.25, 1.0e-12);
  EXPECT_NEAR(output.accepted_points[0].position[2], 33.75, 1.0e-12);
}

TEST(MultiviewBaseGeometry, EnclosingAabbContainsEveryTransformedCorner)
{
  const auto source = source_surflet();
  const auto transform = quarter_turn_transform();
  semantic_vision::BaseFrameSemanticSurflet output;
  ASSERT_TRUE(
    semantic_vision::transform_base_frame_semantic_surflet(source, transform, "robot_base", output)
      .is_ok());

  for (const cv::Vec3d & source_corner :
       semantic_vision::axis_aligned_box_corners(source.accepted_aabb)) {
    const cv::Vec3d corner = semantic_vision::transform_point(transform, source_corner);
    for (int axis = 0; axis < 3; ++axis) {
      EXPECT_GE(corner[axis], output.enclosing_aabb.minimum[axis] - 1.0e-12);
      EXPECT_LE(corner[axis], output.enclosing_aabb.maximum[axis] + 1.0e-12);
    }
  }
  EXPECT_EQ(output.enclosing_aabb.minimum, cv::Vec3d(6.0, 21.0, 33.0));
  EXPECT_EQ(output.enclosing_aabb.maximum, cv::Vec3d(8.0, 22.0, 36.0));
}

TEST(MultiviewBaseGeometry, RejectsInvalidGeometry)
{
  auto source = source_surflet();
  source.geometry_valid = false;
  semantic_vision::BaseFrameSemanticSurflet output;
  const semantic_vision::Status status = semantic_vision::transform_base_frame_semantic_surflet(
    source, quarter_turn_transform(), "robot_base", output);
  EXPECT_FALSE(status.is_ok());
  EXPECT_EQ(status.code(), semantic_vision::StatusCode::kInvalidArgument);
}

}  // namespace

TEST(MultiviewBaseGeometryTest, SelectsNewestAcceptedSourceTimestamp)
{
  std::int64_t output = 0;

  const semantic_vision::Status status = semantic_vision::newest_accepted_timestamp(
    {1700000000000000001LL, 1700000000000000003LL, 1700000000000000002LL}, output);

  ASSERT_TRUE(status.is_ok()) << status.message();
  EXPECT_EQ(output, 1700000000000000003LL);
}
