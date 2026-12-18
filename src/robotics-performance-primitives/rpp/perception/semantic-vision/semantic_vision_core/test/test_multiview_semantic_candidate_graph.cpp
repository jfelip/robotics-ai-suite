// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "semantic_vision_core/multiview_semantic_candidate_graph.h"

namespace semantic_vision
{
namespace
{

BaseFrameSemanticSurflet surflet(
  const std::string & camera_id, int class_id, bool geometry_valid = true)
{
  BaseFrameSemanticSurflet value;
  value.identity.camera_id = camera_id;
  value.class_id = class_id;
  value.geometry_valid = geometry_valid;
  return value;
}

TEST(MultiviewSemanticCandidateGraph, ConnectsSameClassAcrossCameras)
{
  const std::vector<BaseFrameSemanticSurflet> surflets{
    surflet("front_yp", 1),
    surflet("front_yn", 1),
    surflet("back_yp", 2),
    surflet("back_yn", 1),
  };

  const std::vector<MultiviewSemanticCandidateEdge> edges =
    build_multiview_semantic_candidate_edges(surflets);

  ASSERT_EQ(edges.size(), 3U);
  EXPECT_EQ(edges[0].first_surflet, 0U);
  EXPECT_EQ(edges[0].second_surflet, 1U);
  EXPECT_EQ(edges[1].first_surflet, 0U);
  EXPECT_EQ(edges[1].second_surflet, 3U);
  EXPECT_EQ(edges[2].first_surflet, 1U);
  EXPECT_EQ(edges[2].second_surflet, 3U);
}

TEST(MultiviewSemanticCandidateGraph, RejectsSameCameraClassMismatchAndInvalidGeometry)
{
  const std::vector<BaseFrameSemanticSurflet> surflets{
    surflet("front_yp", 1),
    surflet("front_yp", 1),
    surflet("front_yn", 2),
    surflet("back_yp", 1, false),
  };

  EXPECT_TRUE(build_multiview_semantic_candidate_edges(surflets).empty());
}

TEST(MultiviewSemanticCandidateGraph, ClassifiesDistanceAgainstLargerObbExtent)
{
  BaseFrameSemanticSurflet first = surflet("front_yp", 1);
  first.arithmetic_centroid = cv::Vec3d(0.0, 0.0, 0.0);
  first.obb.pose.position = first.arithmetic_centroid;
  first.obb.size = cv::Vec3d(0.20, 0.10, 0.08);
  BaseFrameSemanticSurflet second = surflet("back_yn", 1);
  second.arithmetic_centroid = cv::Vec3d(0.19, 0.0, 0.0);
  second.obb.pose.position = second.arithmetic_centroid;
  second.obb.size = cv::Vec3d(0.15, 0.12, 0.10);

  std::vector<MultiviewSemanticCandidateEdge> edges =
    build_multiview_semantic_candidate_edges({first, second});

  ASSERT_EQ(edges.size(), 1U);
  EXPECT_DOUBLE_EQ(edges[0].centroid_distance_m, 0.19);
  EXPECT_DOUBLE_EQ(edges[0].maximum_obb_extent_m, 0.20);
  EXPECT_FALSE(edges[0].spatially_far);
  EXPECT_EQ(edges[0].level, MultiviewEdgeLevel::kE01ExtentNearCandidate);

  second.arithmetic_centroid = cv::Vec3d(0.21, 0.0, 0.0);
  second.obb.pose.position = second.arithmetic_centroid;
  edges = build_multiview_semantic_candidate_edges({first, second});

  ASSERT_EQ(edges.size(), 1U);
  EXPECT_TRUE(edges[0].spatially_far);
  EXPECT_EQ(edges[0].level, MultiviewEdgeLevel::kE00RemoteCandidate);
}

TEST(MultiviewSemanticCandidateGraph, ObbContactOverridesDistanceHeuristic)
{
  BaseFrameSemanticSurflet first = surflet("front_yp", 1);
  first.arithmetic_centroid = cv::Vec3d(0.0, 0.0, 0.0);
  first.obb.pose.position = first.arithmetic_centroid;
  first.obb.size = cv::Vec3d(1.0, 1.0, 1.0);
  BaseFrameSemanticSurflet second = surflet("back_yn", 1);
  second.arithmetic_centroid = cv::Vec3d(1.1, 0.0, 0.0);
  second.obb.pose.position = second.arithmetic_centroid;
  second.obb.pose.orientation = cv::Vec4d(0.0, 0.0, 0.3826834323650898, 0.9238795325112867);
  second.obb.size = cv::Vec3d(1.0, 1.0, 1.0);

  const std::vector<MultiviewSemanticCandidateEdge> edges =
    build_multiview_semantic_candidate_edges({first, second});

  ASSERT_EQ(edges.size(), 1U);
  EXPECT_TRUE(edges[0].spatially_far);
  EXPECT_EQ(edges[0].level, MultiviewEdgeLevel::kE02ObbContact);
}

}  // namespace
}  // namespace semantic_vision
