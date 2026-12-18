// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cmath>

#include "semantic_vision_core/multiview_obb_contact.h"

namespace semantic_vision
{
namespace
{

OrientedBox3d box(const cv::Vec3d & center, const cv::Vec3d & size, double yaw_radians = 0.0)
{
  OrientedBox3d value;
  value.pose.position = center;
  value.pose.orientation =
    cv::Vec4d(0.0, 0.0, std::sin(0.5 * yaw_radians), std::cos(0.5 * yaw_radians));
  value.size = size;
  return value;
}

TEST(MultiviewObbContact, DetectsAlignedOverlapAndTouch)
{
  const OrientedBox3d first = box(cv::Vec3d(0.0, 0.0, 0.0), cv::Vec3d(1.0, 1.0, 1.0));

  EXPECT_TRUE(
    oriented_boxes_intersect_sat(first, box(cv::Vec3d(0.5, 0.0, 0.0), cv::Vec3d(1.0, 1.0, 1.0))));
  EXPECT_TRUE(
    oriented_boxes_intersect_sat(first, box(cv::Vec3d(1.0, 0.0, 0.0), cv::Vec3d(1.0, 1.0, 1.0))));
}

TEST(MultiviewObbContact, RejectsSeparatedBoxes)
{
  EXPECT_FALSE(oriented_boxes_intersect_sat(
    box(cv::Vec3d(0.0, 0.0, 0.0), cv::Vec3d(1.0, 1.0, 1.0)),
    box(cv::Vec3d(1.01, 0.0, 0.0), cv::Vec3d(1.0, 1.0, 1.0))));
}

TEST(MultiviewObbContact, TestsRotatedContactWithoutDistancePrefilter)
{
  constexpr double quarter_pi = 0.7853981633974483;
  const OrientedBox3d first = box(cv::Vec3d(0.0, 0.0, 0.0), cv::Vec3d(1.0, 1.0, 1.0));
  const OrientedBox3d rotated = box(cv::Vec3d(1.1, 0.0, 0.0), cv::Vec3d(1.0, 1.0, 1.0), quarter_pi);

  EXPECT_GT(cv::norm(rotated.pose.position - first.pose.position), 1.0);
  EXPECT_TRUE(oriented_boxes_intersect_sat(first, rotated));
}

}  // namespace
}  // namespace semantic_vision
