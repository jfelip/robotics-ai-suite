// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include "semantic_vision_core/multiview_convex_hull_3d.h"

namespace semantic_vision
{
namespace
{

void add_point(BaseFrameSemanticSurflet & surflet, double x, double y, double z)
{
  SurfletPointSample sample;
  sample.position = cv::Vec3d(x, y, z);
  surflet.accepted_points.push_back(sample);
}

std::vector<ConvexHullTriangle3d> box_hull(const cv::Vec3d & minimum, const cv::Vec3d & maximum)
{
  BaseFrameSemanticSurflet surflet;
  for (int index = 0; index < 8; ++index) {
    add_point(
      surflet, (index & 1) == 0 ? minimum[0] : maximum[0],
      (index & 2) == 0 ? minimum[1] : maximum[1], (index & 4) == 0 ? minimum[2] : maximum[2]);
  }
  std::vector<ConvexHullTriangle3d> triangles;
  EXPECT_TRUE(build_convex_hull_3d(surflet, triangles).is_ok());
  return triangles;
}

TEST(MultiviewConvexHull3d, BuildsTetrahedronFacets)
{
  BaseFrameSemanticSurflet surflet;
  add_point(surflet, 0.0, 0.0, 0.0);
  add_point(surflet, 1.0, 0.0, 0.0);
  add_point(surflet, 0.0, 1.0, 0.0);
  add_point(surflet, 0.0, 0.0, 1.0);
  add_point(surflet, 0.1, 0.1, 0.1);
  std::vector<ConvexHullTriangle3d> triangles;

  const Status status = build_convex_hull_3d(surflet, triangles);

  ASSERT_TRUE(status.is_ok());
  EXPECT_EQ(triangles.size(), 4U);
  const cv::Vec3d interior(0.25, 0.25, 0.25);
  for (const ConvexHullTriangle3d & triangle : triangles) {
    const cv::Vec3d normal = (triangle[1] - triangle[0]).cross(triangle[2] - triangle[0]);
    const cv::Vec3d face_center = (triangle[0] + triangle[1] + triangle[2]) / 3.0;
    EXPECT_GT(normal.dot(face_center - interior), 0.0);
  }
}

TEST(MultiviewConvexHull3d, HandlesCoplanarSurfaceWithQhullJoggle)
{
  BaseFrameSemanticSurflet surflet;
  add_point(surflet, -1.0, -1.0, 0.0);
  add_point(surflet, 1.0, -1.0, 0.0);
  add_point(surflet, 1.0, 1.0, 0.0);
  add_point(surflet, -1.0, 1.0, 0.0);
  add_point(surflet, 0.0, 0.0, 0.0);
  std::vector<ConvexHullTriangle3d> triangles;

  const Status status = build_convex_hull_3d(surflet, triangles);

  ASSERT_TRUE(status.is_ok());
  EXPECT_FALSE(triangles.empty());
}

TEST(MultiviewConvexHull3d, DetectsVolumeOverlap)
{
  const std::vector<ConvexHullTriangle3d> first =
    box_hull(cv::Vec3d(0.0, 0.0, 0.0), cv::Vec3d(1.0, 1.0, 1.0));
  const std::vector<ConvexHullTriangle3d> second =
    box_hull(cv::Vec3d(0.5, 0.5, 0.5), cv::Vec3d(1.5, 1.5, 1.5));

  EXPECT_TRUE(convex_hulls_intersect(first, second));
}

TEST(MultiviewConvexHull3d, DetectsSinglePointContact)
{
  const std::vector<ConvexHullTriangle3d> first =
    box_hull(cv::Vec3d(0.0, 0.0, 0.0), cv::Vec3d(1.0, 1.0, 1.0));
  const std::vector<ConvexHullTriangle3d> second =
    box_hull(cv::Vec3d(1.0, 1.0, 1.0), cv::Vec3d(2.0, 2.0, 2.0));

  EXPECT_TRUE(convex_hulls_intersect(first, second));
}

TEST(MultiviewConvexHull3d, RejectsSeparatedHulls)
{
  const std::vector<ConvexHullTriangle3d> first =
    box_hull(cv::Vec3d(0.0, 0.0, 0.0), cv::Vec3d(1.0, 1.0, 1.0));
  const std::vector<ConvexHullTriangle3d> second =
    box_hull(cv::Vec3d(1.01, 0.0, 0.0), cv::Vec3d(2.01, 1.0, 1.0));

  EXPECT_FALSE(convex_hulls_intersect(first, second));
}

}  // namespace
}  // namespace semantic_vision
