// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <opencv2/core.hpp>

#include "semantic_vision_core/semantic_surflet_geometry.h"

namespace
{

semantic_vision::CameraCalibration calibration()
{
  semantic_vision::CameraCalibration output;
  output.width = 20;
  output.height = 20;
  output.fx = 100.0;
  output.fy = 100.0;
  output.cx = 10.0;
  output.cy = 10.0;
  return output;
}

semantic_vision::SourcePixelRoi roi()
{
  semantic_vision::SourcePixelRoi output;
  output.x = 5;
  output.y = 5;
  output.width = 10;
  output.height = 10;
  return output;
}

semantic_vision::SemanticSurfletGeometryConfig unfiltered_config()
{
  semantic_vision::SemanticSurfletGeometryConfig config;
  config.minimum_component_points = 3U;
  return config;
}

std::uint8_t state_at_source(
  const semantic_vision::SemanticSurfletGeometry & output, const int source_column,
  const int source_row)
{
  return output.support_state_patch.at<std::uint8_t>(
    source_row - output.evidence_roi.y, source_column - output.evidence_roi.x);
}

std::uint16_t depth_mm_at_source(
  const semantic_vision::SemanticSurfletGeometry & output, const int source_column,
  const int source_row)
{
  return output.accepted_depth_patch.at<std::uint16_t>(
    source_row - output.evidence_roi.y, source_column - output.evidence_roi.x);
}

void expect_support_partition(const semantic_vision::SemanticSurfletGeometry & output)
{
  ASSERT_EQ(output.support_state_patch.size(), output.rgb_patch.size());
  ASSERT_EQ(output.accepted_depth_patch.size(), output.rgb_patch.size());
  std::size_t accepted = 0U;
  std::size_t rejected = 0U;
  std::size_t missing = 0U;
  for (int row = 0; row < output.support_state_patch.rows; ++row) {
    for (int column = 0; column < output.support_state_patch.cols; ++column) {
      const std::uint8_t state = output.support_state_patch.at<std::uint8_t>(row, column);
      const std::uint16_t depth = output.accepted_depth_patch.at<std::uint16_t>(row, column);
      if (
        state == static_cast<std::uint8_t>(
                   semantic_vision::SemanticSurfletSupportState::kAcceptedMeasuredDepth)) {
        ++accepted;
        EXPECT_GT(depth, 0U);
      } else {
        EXPECT_EQ(depth, 0U);
        if (
          state == static_cast<std::uint8_t>(
                     semantic_vision::SemanticSurfletSupportState::kMissingDepthUnresolved)) {
          ++missing;
        } else if (
          state >=
            static_cast<std::uint8_t>(
              semantic_vision::SemanticSurfletSupportState::kMeasuredDepthRejectedGraphErosion) &&
          state <= static_cast<std::uint8_t>(semantic_vision::SemanticSurfletSupportState::
                                               kMeasuredDepthRejectedComponentTooSmall)) {
          ++rejected;
        }
      }
    }
  }
  EXPECT_EQ(accepted, output.accepted_image_area_px2);
  EXPECT_EQ(rejected, output.rejected_point_count);
  EXPECT_EQ(missing, output.missing_depth_count);
  EXPECT_EQ(
    output.mask_pixel_count,
    output.accepted_image_area_px2 + output.rejected_point_count + output.missing_depth_count);
  EXPECT_EQ(
    output.raw_depth_valid_count, output.accepted_image_area_px2 + output.rejected_point_count);
  EXPECT_EQ(
    static_cast<std::size_t>(cv::countNonZero(output.accepted_depth_patch)),
    output.accepted_image_area_px2);
}

void expect_same_semantic_geometry(
  const semantic_vision::SemanticSurfletGeometry & first,
  const semantic_vision::SemanticSurfletGeometry & second)
{
  EXPECT_EQ(first.accepted_image_area_px2, second.accepted_image_area_px2);
  EXPECT_EQ(first.visible_surface_triangle_count, second.visible_surface_triangle_count);
  EXPECT_NEAR(first.visible_surface_area_m2, second.visible_surface_area_m2, 1.0e-12);
  EXPECT_NEAR(first.camera_projected_area_m2, second.camera_projected_area_m2, 1.0e-12);
  EXPECT_EQ(first.surface_geometric_median_converged, second.surface_geometric_median_converged);
  EXPECT_EQ(first.surface_geometric_median_iterations, second.surface_geometric_median_iterations);
  EXPECT_DOUBLE_EQ(first.normal_observability_score, second.normal_observability_score);
  EXPECT_DOUBLE_EQ(first.tangent_observability_score, second.tangent_observability_score);
  EXPECT_EQ(first.normal_observable, second.normal_observable);
  EXPECT_EQ(first.tangent_observable, second.tangent_observable);
  EXPECT_EQ(
    first.camera_facing_normal_sign_observable, second.camera_facing_normal_sign_observable);
  EXPECT_EQ(first.normal_axis_source, second.normal_axis_source);
  EXPECT_EQ(first.tangent_axis_source, second.tangent_axis_source);
  for (int axis = 0; axis < 3; ++axis) {
    EXPECT_NEAR(
      first.arithmetic_surface_centroid[axis], second.arithmetic_surface_centroid[axis], 1.0e-12);
    EXPECT_NEAR(
      first.surface_geometric_median[axis], second.surface_geometric_median[axis], 1.0e-12);
    EXPECT_NEAR(
      first.accepted_surface_aabb_min[axis], second.accepted_surface_aabb_min[axis], 1.0e-12);
    EXPECT_NEAR(
      first.accepted_surface_aabb_max[axis], second.accepted_surface_aabb_max[axis], 1.0e-12);
    EXPECT_NEAR(first.pca_eigenvalues[axis], second.pca_eigenvalues[axis], 1.0e-12);
    EXPECT_NEAR(first.obb_center[axis], second.obb_center[axis], 1.0e-12);
    EXPECT_NEAR(first.obb_size[axis], second.obb_size[axis], 1.0e-12);
    for (int row = 0; row < 3; ++row) {
      EXPECT_NEAR(first.pca_axes(row, axis), second.pca_axes(row, axis), 1.0e-12);
    }
  }
}

}  // namespace

TEST(SemanticSurfletGeometryTest, ComputesFlatSurfaceTriangleArea)
{
  const cv::Mat depth(2, 2, CV_32FC1, cv::Scalar(1.0F));
  semantic_vision::SourcePixelRoi area_roi;
  area_roi.x = 9;
  area_roi.y = 9;
  area_roi.width = 2;
  area_roi.height = 2;
  semantic_vision::DepthContinuityPolicy continuity;
  double visible_area_m2 = 0.0;
  double projected_area_m2 = 0.0;
  std::size_t triangle_count = 0U;

  const semantic_vision::Status status = semantic_vision::compute_visible_surface_areas(
    depth, area_roi, calibration(), continuity, visible_area_m2, projected_area_m2, triangle_count);

  ASSERT_TRUE(status.is_ok()) << status.message();
  EXPECT_EQ(triangle_count, 2U);
  EXPECT_NEAR(visible_area_m2, 0.0001, 1.0e-12);
  EXPECT_NEAR(projected_area_m2, 0.0001, 1.0e-12);
}

TEST(SemanticSurfletGeometryTest, ProjectedAreaUsesCameraImagePlane)
{
  cv::Mat depth(2, 2, CV_32FC1);
  depth.at<float>(0, 0) = 1.0F;
  depth.at<float>(0, 1) = 1.1F;
  depth.at<float>(1, 0) = 1.0F;
  depth.at<float>(1, 1) = 1.1F;
  semantic_vision::SourcePixelRoi area_roi{9, 9, 2, 2};
  semantic_vision::DepthContinuityPolicy continuity;
  continuity.absolute_floor_m = 1.0F;
  continuity.inverse_depth_jump_m_inv = 0.0F;
  double visible_area_m2 = 0.0;
  double projected_area_m2 = 0.0;
  std::size_t triangle_count = 0U;

  const semantic_vision::Status status = semantic_vision::compute_visible_surface_areas(
    depth, area_roi, calibration(), continuity, visible_area_m2, projected_area_m2, triangle_count);

  ASSERT_TRUE(status.is_ok()) << status.message();
  EXPECT_EQ(triangle_count, 2U);
  EXPECT_GT(visible_area_m2, projected_area_m2);
  const cv::Vec3d first = calibration().project(9, 9, 1.0F);
  const cv::Vec3d second = calibration().project(10, 9, 1.1F);
  const cv::Vec3d third = calibration().project(9, 10, 1.0F);
  const cv::Vec3d area_vector = 0.5 * (second - first).cross(third - first);
  EXPECT_NEAR(
    projected_area_m2 / visible_area_m2, std::abs(area_vector[2]) / cv::norm(area_vector), 1.0e-12);
}

TEST(SemanticSurfletGeometryTest, GeometricMedianIsRobustToOutlier)
{
  const std::vector<cv::Vec3d> points{
    cv::Vec3d(-1.0, 0.0, 0.0), cv::Vec3d(0.0, 0.0, 0.0),   cv::Vec3d(0.0, 0.0, 0.0),
    cv::Vec3d(1.0, 0.0, 0.0),  cv::Vec3d(100.0, 0.0, 0.0),
  };
  semantic_vision::GeometricMedianResult result;

  const semantic_vision::Status status =
    semantic_vision::compute_geometric_median(points, 1.0e-9, 64U, result);

  ASSERT_TRUE(status.is_ok()) << status.message();
  EXPECT_TRUE(result.converged);
  EXPECT_NEAR(result.point[0], 0.0, 1.0e-9);
  EXPECT_NEAR(result.point[1], 0.0, 1.0e-12);
  EXPECT_NEAR(result.point[2], 0.0, 1.0e-12);
}

TEST(SemanticSurfletGeometryTest, GeometricMedianHandlesCoincidentPoints)
{
  const std::vector<cv::Vec3d> points{
    cv::Vec3d(0.25, -0.5, 1.0),
    cv::Vec3d(0.25, -0.5, 1.0),
    cv::Vec3d(0.25, -0.5, 1.0),
  };
  semantic_vision::GeometricMedianResult result;

  const semantic_vision::Status status =
    semantic_vision::compute_geometric_median(points, 1.0e-9, 64U, result);

  ASSERT_TRUE(status.is_ok()) << status.message();
  EXPECT_TRUE(result.converged);
  EXPECT_EQ(result.iterations, 0U);
  EXPECT_NEAR(cv::norm(result.point - points.front()), 0.0, 1.0e-12);
}

TEST(SemanticSurfletGeometryTest, GeometricMedianReportsIterationLimit)
{
  const std::vector<cv::Vec3d> points{
    cv::Vec3d(0.0, 0.0, 0.0),
    cv::Vec3d(2.0, 0.0, 0.0),
    cv::Vec3d(0.0, 3.0, 0.0),
  };
  semantic_vision::GeometricMedianResult result;

  const semantic_vision::Status status =
    semantic_vision::compute_geometric_median(points, 1.0e-15, 1U, result);

  ASSERT_TRUE(status.is_ok()) << status.message();
  EXPECT_FALSE(result.converged);
  EXPECT_EQ(result.iterations, 1U);
}

TEST(SemanticSurfletGeometryTest, PublishesMeasuredOnlySupportPolicy)
{
  EXPECT_STREQ(
    semantic_vision::semantic_surflet_support_policy_identity(), "measured-accepted-only-v1");
}

TEST(SemanticSurfletGeometryTest, ProjectsIntegerPixelCenters)
{
  const cv::Vec3d point = calibration().project(10, 10, 2.0F);

  EXPECT_DOUBLE_EQ(point[0], 0.0);
  EXPECT_DOUBLE_EQ(point[1], 0.0);
  EXPECT_DOUBLE_EQ(point[2], 2.0);
}

TEST(SemanticSurfletGeometryTest, ContinuityThresholdGrowsWithRange)
{
  semantic_vision::DepthContinuityPolicy policy;
  policy.absolute_floor_m = 0.01F;
  policy.inverse_depth_jump_m_inv = 0.02F;

  EXPECT_TRUE(policy.accepts(1.0F, 1.025F));
  EXPECT_FALSE(policy.accepts(1.0F, 1.05F));
  EXPECT_TRUE(policy.accepts(2.0F, 2.08F));
}

TEST(SemanticSurfletGeometryTest, GraphErosionUsesTopologicalBoundaryLayers)
{
  const cv::Mat mask(5, 5, CV_8UC1, cv::Scalar(1));
  const cv::Mat depth(5, 5, CV_32FC1, cv::Scalar(1.0F));
  semantic_vision::MeasuredSupportGraphConfig config;
  config.erosion_layers = 1;
  semantic_vision::MeasuredSupportGraphResult output;

  ASSERT_TRUE(semantic_vision::build_measured_support_graph(mask, depth, config, output).is_ok());

  EXPECT_EQ(output.valid_node_count, 25U);
  EXPECT_EQ(output.accepted_edge_count, 72U);
  EXPECT_EQ(output.boundary_node_count, 16U);
  EXPECT_EQ(output.eroded_node_count, 9U);
  EXPECT_EQ(output.component_count, 1U);
  EXPECT_EQ(output.dominant_node_count, 9U);
  EXPECT_EQ(output.topological_distance.at<int>(0, 0), 0);
  EXPECT_EQ(output.topological_distance.at<int>(1, 1), 1);
  EXPECT_EQ(output.topological_distance.at<int>(2, 2), 2);
  EXPECT_EQ(cv::countNonZero(output.dominant_mask), 9);

  config.erosion_layers = 2;
  ASSERT_TRUE(semantic_vision::build_measured_support_graph(mask, depth, config, output).is_ok());
  EXPECT_EQ(output.eroded_node_count, 1U);
  EXPECT_EQ(output.dominant_node_count, 1U);
}

TEST(SemanticSurfletGeometryTest, GraphUsesFixedPairwiseDepthJump)
{
  const cv::Mat mask(1, 2, CV_8UC1, cv::Scalar(1));
  cv::Mat depth(1, 2, CV_32FC1, cv::Scalar(1.0F));
  semantic_vision::MeasuredSupportGraphConfig config;
  config.maximum_depth_jump_m = 0.01;
  semantic_vision::MeasuredSupportGraphResult output;

  depth.at<float>(0, 1) = 1.009F;
  ASSERT_TRUE(semantic_vision::build_measured_support_graph(mask, depth, config, output).is_ok());
  EXPECT_EQ(output.accepted_edge_count, 1U);
  EXPECT_EQ(output.component_count, 1U);

  depth.at<float>(0, 1) = 1.011F;
  ASSERT_TRUE(semantic_vision::build_measured_support_graph(mask, depth, config, output).is_ok());
  EXPECT_EQ(output.accepted_edge_count, 0U);
  EXPECT_EQ(output.component_count, 2U);
  EXPECT_EQ(output.dominant_node_count, 1U);
  EXPECT_EQ(output.dominant_mask.at<std::uint8_t>(0, 0), 1U);
  EXPECT_EQ(output.dominant_mask.at<std::uint8_t>(0, 1), 0U);
}

TEST(SemanticSurfletGeometryTest, GraphDoesNotRelaxDiagonalDepthJump)
{
  cv::Mat mask = cv::Mat::zeros(2, 2, CV_8UC1);
  cv::Mat depth(2, 2, CV_32FC1, cv::Scalar(std::numeric_limits<float>::quiet_NaN()));
  mask.at<std::uint8_t>(0, 0) = 1U;
  mask.at<std::uint8_t>(1, 1) = 1U;
  depth.at<float>(0, 0) = 1.0F;
  depth.at<float>(1, 1) = 1.011F;
  semantic_vision::MeasuredSupportGraphConfig config;
  config.maximum_depth_jump_m = 0.01;
  semantic_vision::MeasuredSupportGraphResult output;

  ASSERT_TRUE(semantic_vision::build_measured_support_graph(mask, depth, config, output).is_ok());

  EXPECT_EQ(output.accepted_edge_count, 0U);
  EXPECT_EQ(output.component_count, 2U);
}

TEST(SemanticSurfletGeometryTest, GraphUsesLargestCardinalityAndStableTieOrder)
{
  cv::Mat mask = cv::Mat::zeros(3, 3, CV_8UC1);
  cv::Mat depth(3, 3, CV_32FC1, cv::Scalar(std::numeric_limits<float>::quiet_NaN()));
  mask.at<std::uint8_t>(0, 0) = 1U;
  mask.at<std::uint8_t>(1, 1) = 1U;
  depth.at<float>(0, 0) = 1.0F;
  depth.at<float>(1, 1) = 1.0F;
  semantic_vision::MeasuredSupportGraphResult output;

  ASSERT_TRUE(semantic_vision::build_measured_support_graph(
                mask, depth, semantic_vision::MeasuredSupportGraphConfig(), output)
                .is_ok());

  EXPECT_EQ(output.accepted_edge_count, 1U);
  EXPECT_EQ(output.component_count, 2U);
  EXPECT_EQ(output.dominant_node_count, 1U);
  EXPECT_EQ(output.dominant_mask.at<std::uint8_t>(0, 0), 1U);
  EXPECT_EQ(output.dominant_mask.at<std::uint8_t>(1, 1), 0U);
}

TEST(SemanticSurfletGeometryTest, BuildsAlignedFlatSurfaceGeometry)
{
  const cv::Mat rgb(20, 20, CV_8UC3, cv::Scalar(20, 40, 60));
  const cv::Mat mask(10, 10, CV_8UC1, cv::Scalar(255));
  const cv::Mat depth(20, 20, CV_16UC1, cv::Scalar(1000));
  const semantic_vision::SemanticSurfletGeometryBuilder builder(unfiltered_config());
  semantic_vision::SemanticSurfletGeometry output;

  const semantic_vision::Status status =
    builder.build(rgb, mask, depth, roi(), calibration(), 0.001F, output);

  ASSERT_TRUE(status.is_ok()) << status.message();
  EXPECT_EQ(output.evidence_roi.x, 3);
  EXPECT_EQ(output.evidence_roi.y, 3);
  EXPECT_EQ(output.evidence_roi.width, 14);
  EXPECT_EQ(output.evidence_roi.height, 14);
  EXPECT_EQ(output.rgb_patch.size(), cv::Size(14, 14));
  EXPECT_EQ(output.support_state_patch.type(), CV_8UC1);
  EXPECT_EQ(output.accepted_depth_patch.type(), CV_16UC1);
  EXPECT_EQ(output.mask_pixel_count, 100U);
  EXPECT_EQ(output.local_support_count, 100U);
  EXPECT_EQ(output.accepted_image_area_px2, 100U);
  EXPECT_EQ(output.rejected_point_count, 0U);
  EXPECT_EQ(output.missing_depth_count, 0U);
  EXPECT_EQ(output.component_count, 1U);
  EXPECT_EQ(output.visible_surface_triangle_count, 162U);
  EXPECT_NEAR(output.visible_surface_area_m2, 0.0081, 1.0e-12);
  EXPECT_NEAR(output.camera_projected_area_m2, 0.0081, 1.0e-12);
  EXPECT_NEAR(output.arithmetic_surface_centroid[0], -0.005, 1.0e-9);
  EXPECT_NEAR(output.arithmetic_surface_centroid[1], -0.005, 1.0e-9);
  EXPECT_NEAR(output.arithmetic_surface_centroid[2], 1.0, 1.0e-9);
  EXPECT_TRUE(output.surface_geometric_median_converged);
  EXPECT_NEAR(output.surface_geometric_median[0], -0.005, 1.0e-9);
  EXPECT_NEAR(output.surface_geometric_median[1], -0.005, 1.0e-9);
  EXPECT_NEAR(output.surface_geometric_median[2], 1.0, 1.0e-9);
  EXPECT_NEAR(output.accepted_surface_aabb_min[0], -0.05, 1.0e-9);
  EXPECT_NEAR(output.accepted_surface_aabb_max[0], 0.04, 1.0e-9);
  EXPECT_NEAR(output.accepted_surface_aabb_center[0], -0.005, 1.0e-9);
  EXPECT_NEAR(output.raw_measured_aabb_center[0], -0.005, 1.0e-9);
  EXPECT_NEAR(output.obb_size[2], 0.0, 1.0e-9);
  const cv::Vec3d axis_x(output.pca_axes(0, 0), output.pca_axes(1, 0), output.pca_axes(2, 0));
  const cv::Vec3d axis_y(output.pca_axes(0, 1), output.pca_axes(1, 1), output.pca_axes(2, 1));
  const cv::Vec3d axis_z(output.pca_axes(0, 2), output.pca_axes(1, 2), output.pca_axes(2, 2));
  EXPECT_GT(axis_z.dot(-output.arithmetic_surface_centroid), 0.0);
  EXPECT_GT(axis_x[0], 0.99);
  EXPECT_NEAR(axis_x.cross(axis_y).dot(axis_z), 1.0, 1.0e-9);
  EXPECT_TRUE(output.normal_observable);
  EXPECT_FALSE(output.tangent_observable);
  EXPECT_TRUE(output.camera_facing_normal_sign_observable);
  EXPECT_EQ(output.normal_axis_source, semantic_vision::SurfletAxisSource::kMeasured);
  EXPECT_EQ(output.tangent_axis_source, semantic_vision::SurfletAxisSource::kCameraCanonical);
  expect_support_partition(output);
}

TEST(SemanticSurfletGeometryTest, ClipsUnifiedEvidenceHaloAtImageBoundary)
{
  const cv::Mat rgb(20, 20, CV_8UC3, cv::Scalar(20, 40, 60));
  const cv::Mat mask(4, 4, CV_8UC1, cv::Scalar(255));
  const cv::Mat depth(20, 20, CV_16UC1, cv::Scalar(1000));
  const semantic_vision::SemanticSurfletGeometryBuilder builder(unfiltered_config());
  semantic_vision::SemanticSurfletGeometry output;
  const semantic_vision::SourcePixelRoi corner_roi{0, 0, 4, 4};

  const semantic_vision::Status status =
    builder.build(rgb, mask, depth, corner_roi, calibration(), 0.001F, output);

  ASSERT_TRUE(status.is_ok()) << status.message();
  EXPECT_EQ(output.evidence_roi.x, 0);
  EXPECT_EQ(output.evidence_roi.y, 0);
  EXPECT_EQ(output.evidence_roi.width, 6);
  EXPECT_EQ(output.evidence_roi.height, 6);
  EXPECT_EQ(output.rgb_patch.size(), cv::Size(6, 6));
  EXPECT_EQ(
    output.support_state_patch.at<std::uint8_t>(3, 3),
    static_cast<std::uint8_t>(
      semantic_vision::SemanticSurfletSupportState::kAcceptedMeasuredDepth));
  EXPECT_EQ(
    output.support_state_patch.at<std::uint8_t>(4, 4),
    static_cast<std::uint8_t>(
      semantic_vision::SemanticSurfletSupportState::kOutsideDetectorSupport));
  EXPECT_EQ(output.accepted_depth_patch.at<std::uint16_t>(4, 4), 0U);
  expect_support_partition(output);
}

TEST(SemanticSurfletGeometryTest, GraphErosionFeedsAcceptedOnlyGeometry)
{
  const cv::Mat rgb(20, 20, CV_8UC3, cv::Scalar(20, 40, 60));
  const cv::Mat mask(10, 10, CV_8UC1, cv::Scalar(255));
  const cv::Mat depth(20, 20, CV_16UC1, cv::Scalar(1000));
  semantic_vision::SemanticSurfletGeometryConfig config = unfiltered_config();
  config.support_graph.erosion_layers = 1;
  const semantic_vision::SemanticSurfletGeometryBuilder builder(config);
  semantic_vision::SemanticSurfletGeometry output;

  const semantic_vision::Status status =
    builder.build(rgb, mask, depth, roi(), calibration(), 0.001F, output);

  ASSERT_TRUE(status.is_ok()) << status.message();
  EXPECT_EQ(output.mask_pixel_count, 100U);
  EXPECT_EQ(output.local_support_count, 64U);
  EXPECT_EQ(output.accepted_image_area_px2, 64U);
  EXPECT_EQ(output.rejected_point_count, 36U);
  EXPECT_EQ(output.component_count, 1U);
  EXPECT_EQ(output.visible_surface_triangle_count, 98U);
  EXPECT_TRUE(output.raw_measured_aabb_valid);
  EXPECT_NEAR(output.raw_measured_aabb_min[0], -0.05, 1.0e-9);
  EXPECT_NEAR(output.raw_measured_aabb_max[0], 0.04, 1.0e-9);
  EXPECT_NEAR(output.accepted_surface_aabb_min[0], -0.04, 1.0e-9);
  EXPECT_NEAR(output.accepted_surface_aabb_max[0], 0.03, 1.0e-9);
  EXPECT_EQ(
    cv::countNonZero(
      output.support_state_patch ==
      static_cast<std::uint8_t>(
        semantic_vision::SemanticSurfletSupportState::kMeasuredDepthRejectedGraphErosion)),
    36);
  std::size_t reconstructed_count = 0U;
  cv::Vec3d reconstructed_min;
  cv::Vec3d reconstructed_max;
  for (int row = 0; row < output.accepted_depth_patch.rows; ++row) {
    for (int column = 0; column < output.accepted_depth_patch.cols; ++column) {
      const bool accepted = output.support_state_patch.at<std::uint8_t>(row, column) ==
                            static_cast<std::uint8_t>(
                              semantic_vision::SemanticSurfletSupportState::kAcceptedMeasuredDepth);
      const std::uint16_t depth_mm = output.accepted_depth_patch.at<std::uint16_t>(row, column);
      if (!accepted) {
        EXPECT_EQ(depth_mm, 0U);
        continue;
      }
      ASSERT_GT(depth_mm, 0U);
      const float depth_m = 0.001F * static_cast<float>(depth_mm);
      const cv::Vec3d point =
        calibration().project(output.evidence_roi.x + column, output.evidence_roi.y + row, depth_m);
      if (reconstructed_count == 0U) {
        reconstructed_min = point;
        reconstructed_max = point;
      }
      for (int axis = 0; axis < 3; ++axis) {
        reconstructed_min[axis] = std::min(reconstructed_min[axis], point[axis]);
        reconstructed_max[axis] = std::max(reconstructed_max[axis], point[axis]);
      }
      ++reconstructed_count;
    }
  }
  EXPECT_EQ(reconstructed_count, output.accepted_image_area_px2);
  for (int axis = 0; axis < 3; ++axis) {
    EXPECT_NEAR(reconstructed_min[axis], output.accepted_surface_aabb_min[axis], 1.0e-12);
    EXPECT_NEAR(reconstructed_max[axis], output.accepted_surface_aabb_max[axis], 1.0e-12);
  }
  expect_support_partition(output);
}

TEST(SemanticSurfletGeometryTest, GraphErosionRetainsAllQualifyingComponents)
{
  const cv::Mat rgb(20, 20, CV_8UC3, cv::Scalar(20, 40, 60));
  const cv::Mat mask(10, 10, CV_8UC1, cv::Scalar(255));
  cv::Mat depth(20, 20, CV_16UC1, cv::Scalar(1000));
  depth(cv::Rect(10, 5, 5, 10)).setTo(1100);
  semantic_vision::SemanticSurfletGeometryConfig config = unfiltered_config();
  config.support_graph.erosion_layers = 1;
  config.minimum_component_surface_area_m2 = 0.0005;
  const semantic_vision::SemanticSurfletGeometryBuilder builder(config);
  semantic_vision::SemanticSurfletGeometry output;

  const semantic_vision::Status status =
    builder.build(rgb, mask, depth, roi(), calibration(), 0.001F, output);

  ASSERT_TRUE(status.is_ok()) << status.message();
  EXPECT_EQ(output.component_count, 2U);
  EXPECT_EQ(output.accepted_image_area_px2, 48U);
  EXPECT_EQ(
    state_at_source(output, 6, 6),
    static_cast<std::uint8_t>(
      semantic_vision::SemanticSurfletSupportState::kAcceptedMeasuredDepth));
  EXPECT_EQ(
    state_at_source(output, 11, 6),
    static_cast<std::uint8_t>(
      semantic_vision::SemanticSurfletSupportState::kAcceptedMeasuredDepth));
  expect_support_partition(output);
}

TEST(SemanticSurfletGeometryTest, GraphErosionRejectsSmallComponentArea)
{
  const cv::Mat rgb(20, 20, CV_8UC3, cv::Scalar(20, 40, 60));
  const cv::Mat mask(10, 10, CV_8UC1, cv::Scalar(255));
  cv::Mat depth(20, 20, CV_16UC1, cv::Scalar(1000));
  depth(cv::Rect(11, 5, 4, 10)).setTo(1100);
  semantic_vision::SemanticSurfletGeometryConfig config = unfiltered_config();
  config.support_graph.erosion_layers = 1;
  config.minimum_component_surface_area_m2 = 0.002;
  const semantic_vision::SemanticSurfletGeometryBuilder builder(config);
  semantic_vision::SemanticSurfletGeometry output;

  const semantic_vision::Status status =
    builder.build(rgb, mask, depth, roi(), calibration(), 0.001F, output);

  ASSERT_TRUE(status.is_ok()) << status.message();
  EXPECT_EQ(output.component_count, 2U);
  EXPECT_EQ(output.accepted_image_area_px2, 32U);
  EXPECT_EQ(
    state_at_source(output, 6, 6),
    static_cast<std::uint8_t>(
      semantic_vision::SemanticSurfletSupportState::kAcceptedMeasuredDepth));
  EXPECT_EQ(
    state_at_source(output, 12, 6),
    static_cast<std::uint8_t>(
      semantic_vision::SemanticSurfletSupportState::kMeasuredDepthRejectedComponentTooSmall));
  expect_support_partition(output);
}

TEST(SemanticSurfletGeometryTest, RejectsDetachedBackgroundComponent)
{
  const cv::Mat rgb(20, 20, CV_8UC3, cv::Scalar(20, 40, 60));
  const cv::Mat mask(10, 10, CV_8UC1, cv::Scalar(255));
  cv::Mat depth(20, 20, CV_16UC1, cv::Scalar(0));
  depth(cv::Rect(5, 5, 7, 10)).setTo(cv::Scalar(1000));
  depth(cv::Rect(12, 5, 3, 10)).setTo(cv::Scalar(2000));
  const semantic_vision::SemanticSurfletGeometryBuilder builder(unfiltered_config());
  semantic_vision::SemanticSurfletGeometry output;

  const semantic_vision::Status status =
    builder.build(rgb, mask, depth, roi(), calibration(), 0.001F, output);

  ASSERT_TRUE(status.is_ok()) << status.message();
  EXPECT_EQ(output.component_count, 2U);
  EXPECT_EQ(output.local_support_count, 100U);
  EXPECT_EQ(output.accepted_image_area_px2, 70U);
  EXPECT_EQ(output.rejected_point_count, 30U);
  EXPECT_EQ(depth_mm_at_source(output, 14, 5), 0U);
  EXPECT_NEAR(output.arithmetic_surface_centroid[2], 1.0, 1.0e-9);
  expect_support_partition(output);
}

TEST(SemanticSurfletGeometryTest, ClassifiesLocalZFailureAsRejectedMeasured)
{
  const cv::Mat rgb(20, 20, CV_8UC3, cv::Scalar(20, 40, 60));
  const cv::Mat mask(10, 10, CV_8UC1, cv::Scalar(255));
  cv::Mat depth(20, 20, CV_16UC1, cv::Scalar(1000));
  depth.at<std::uint16_t>(10, 10) = 4000U;
  const semantic_vision::SemanticSurfletGeometryBuilder builder(unfiltered_config());
  semantic_vision::SemanticSurfletGeometry output;

  const semantic_vision::Status status =
    builder.build(rgb, mask, depth, roi(), calibration(), 0.001F, output);

  ASSERT_TRUE(status.is_ok()) << status.message();
  EXPECT_EQ(output.raw_depth_valid_count, 100U);
  EXPECT_EQ(output.local_support_count, 99U);
  EXPECT_EQ(output.accepted_image_area_px2, 99U);
  EXPECT_EQ(output.rejected_point_count, 1U);
  EXPECT_EQ(
    state_at_source(output, 10, 10),
    static_cast<std::uint8_t>(
      semantic_vision::SemanticSurfletSupportState::kMeasuredDepthRejectedLegacyPolicy));
  expect_support_partition(output);
}

TEST(SemanticSurfletGeometryTest, PreservesAcceptedMeasuredDepthMillimeters)
{
  const cv::Mat rgb(20, 20, CV_8UC3, cv::Scalar(20, 40, 60));
  const cv::Mat mask(10, 10, CV_8UC1, cv::Scalar(255));
  cv::Mat depth(20, 20, CV_16UC1, cv::Scalar(1000));
  depth.at<std::uint16_t>(10, 10) = 1100U;
  semantic_vision::SemanticSurfletGeometryConfig config = unfiltered_config();
  config.continuity.absolute_floor_m = 0.2F;
  const semantic_vision::SemanticSurfletGeometryBuilder builder(config);
  semantic_vision::SemanticSurfletGeometry output;

  const semantic_vision::Status status =
    builder.build(rgb, mask, depth, roi(), calibration(), 0.001F, output);

  ASSERT_TRUE(status.is_ok()) << status.message();
  EXPECT_EQ(depth_mm_at_source(output, 10, 10), 1100U);
  EXPECT_EQ(
    state_at_source(output, 10, 10),
    static_cast<std::uint8_t>(
      semantic_vision::SemanticSurfletSupportState::kAcceptedMeasuredDepth));
  expect_support_partition(output);
}

TEST(SemanticSurfletGeometryTest, RejectedDepthCannotChangeSemanticGeometry)
{
  const cv::Mat rgb(20, 20, CV_8UC3, cv::Scalar(20, 40, 60));
  const cv::Mat mask(10, 10, CV_8UC1, cv::Scalar(255));
  cv::Mat first_depth(20, 20, CV_16UC1, cv::Scalar(0));
  first_depth(cv::Rect(5, 5, 7, 10)).setTo(cv::Scalar(1000));
  first_depth(cv::Rect(12, 5, 3, 10)).setTo(cv::Scalar(2000));
  cv::Mat second_depth = first_depth.clone();
  second_depth(cv::Rect(12, 5, 3, 10)).setTo(cv::Scalar(4000));
  const semantic_vision::SemanticSurfletGeometryBuilder builder(unfiltered_config());
  semantic_vision::SemanticSurfletGeometry first;
  semantic_vision::SemanticSurfletGeometry second;

  ASSERT_TRUE(builder.build(rgb, mask, first_depth, roi(), calibration(), 0.001F, first).is_ok());
  ASSERT_TRUE(builder.build(rgb, mask, second_depth, roi(), calibration(), 0.001F, second).is_ok());

  EXPECT_EQ(first.rejected_point_count, 30U);
  EXPECT_EQ(second.rejected_point_count, 30U);
  expect_same_semantic_geometry(first, second);
  expect_support_partition(first);
  expect_support_partition(second);
}

TEST(SemanticSurfletGeometryTest, InvalidGeometryRetainsSupportEvidence)
{
  const cv::Mat rgb(20, 20, CV_8UC3, cv::Scalar(20, 40, 60));
  const cv::Mat mask(10, 10, CV_8UC1, cv::Scalar(255));
  const cv::Mat depth(20, 20, CV_16UC1, cv::Scalar(0));
  const semantic_vision::SemanticSurfletGeometryBuilder builder(unfiltered_config());
  semantic_vision::SemanticSurfletGeometry output;

  const semantic_vision::Status status =
    builder.build(rgb, mask, depth, roi(), calibration(), 0.001F, output);

  EXPECT_EQ(status.code(), semantic_vision::StatusCode::kNotFound);
  EXPECT_EQ(output.accepted_image_area_px2, 0U);
  EXPECT_EQ(output.rejected_point_count, 0U);
  EXPECT_EQ(output.missing_depth_count, 100U);
  expect_support_partition(output);
}

TEST(SemanticSurfletGeometryTest, RejectsMaskThatDoesNotMatchAuthoritativeRoi)
{
  const cv::Mat rgb(20, 20, CV_8UC3, cv::Scalar(20, 40, 60));
  const cv::Mat compact_mask(9, 10, CV_8UC1, cv::Scalar(255));
  const cv::Mat depth(20, 20, CV_16UC1, cv::Scalar(1000));
  const semantic_vision::SemanticSurfletGeometryBuilder builder(unfiltered_config());
  semantic_vision::SemanticSurfletGeometry output;

  const semantic_vision::Status status =
    builder.build(rgb, compact_mask, depth, roi(), calibration(), 0.001F, output);

  EXPECT_EQ(status.code(), semantic_vision::StatusCode::kInvalidArgument);
}
