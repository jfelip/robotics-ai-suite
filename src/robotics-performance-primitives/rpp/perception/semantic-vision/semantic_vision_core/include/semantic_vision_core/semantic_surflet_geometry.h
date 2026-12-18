// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__SEMANTIC_SURFLET_GEOMETRY_H_
#define SEMANTIC_VISION_CORE__SEMANTIC_SURFLET_GEOMETRY_H_

#include <array>
#include <cstddef>
#include <cstdint>
#include <opencv2/core.hpp>
#include <vector>

#include "semantic_vision_core/semantic_surflet_frame.h"
#include "semantic_vision_core/source_pixel_roi.h"
#include "semantic_vision_core/status.h"

namespace semantic_vision
{

constexpr int kDefaultGraphErosionLayers = 2;
constexpr int kDefaultGraphMaximumDepthJumpMm = 10;

struct CameraCalibration
{
  int width = 0;
  int height = 0;
  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;

  Status validate() const;
  cv::Vec3d project(int column, int row, float depth_m) const;
};

struct DepthContinuityPolicy
{
  float absolute_floor_m = 0.01F;
  float inverse_depth_jump_m_inv = 0.02F;

  Status validate() const;
  bool accepts(float first_depth_m, float second_depth_m) const;
};

struct MeasuredSupportGraphConfig
{
  // Zero disables graph erosion in direct geometry tests; ROS nodes override
  // this with kDefaultGraphErosionLayers at startup.
  int erosion_layers = 0;
  double maximum_depth_jump_m = 0.001 * static_cast<double>(kDefaultGraphMaximumDepthJumpMm);

  Status validate() const;
};

struct MeasuredSupportGraphResult
{
  cv::Mat boundary_mask;
  cv::Mat topological_distance;
  cv::Mat eroded_mask;
  cv::Mat component_labels;
  cv::Mat dominant_mask;
  std::vector<std::size_t> component_sizes;
  std::size_t valid_node_count = 0U;
  std::size_t accepted_edge_count = 0U;
  std::size_t boundary_node_count = 0U;
  std::size_t eroded_node_count = 0U;
  std::size_t component_count = 0U;
  std::size_t dominant_node_count = 0U;
};

Status build_measured_support_graph(
  const cv::Mat & mask, const cv::Mat & measured_depth, const MeasuredSupportGraphConfig & config,
  MeasuredSupportGraphResult & output);

struct SemanticSurfletGeometryConfig
{
  DepthContinuityPolicy continuity;
  MeasuredSupportGraphConfig support_graph;
  std::size_t minimum_component_points = 16U;
  double minimum_component_surface_area_m2 = 0.0005;
  double pca_normal_observability_ratio = 0.08;
  double pca_degeneracy_ratio = 0.08;

  Status validate() const;
};

enum class SemanticSurfletSupportState : std::uint8_t
{
  kOutsideDetectorSupport = 0,
  kAcceptedMeasuredDepth = 1,
  kMissingDepthUnresolved = 2,
  kMeasuredDepthRejectedGraphErosion = 4,
  kMeasuredDepthRejectedNonDominantComponent = 5,
  kMeasuredDepthRejectedLegacyPolicy = 6,
  kMeasuredDepthRejectedComponentTooSmall = 7,
};

enum class SemanticSurfletRejectionReason : std::uint8_t
{
  kNone = 0,
  kGraphErosion = 1,
  kNonDominantComponent = 2,
  kLegacyDepthSupport = 3,
  kComponentTooSmall = 4,
};

struct SemanticSurfletGeometry
{
  SourcePixelRoi evidence_roi;
  cv::Mat rgb_patch;
  cv::Mat support_state_patch;
  cv::Mat accepted_depth_patch;
  std::size_t mask_pixel_count = 0U;
  std::size_t raw_depth_valid_count = 0U;
  std::size_t local_support_count = 0U;
  std::size_t accepted_image_area_px2 = 0U;
  std::size_t rejected_point_count = 0U;
  std::size_t missing_depth_count = 0U;
  std::size_t component_count = 0U;
  double depth_valid_fraction = 0.0;
  double dominant_component_fraction = 0.0;
  cv::Vec3d arithmetic_surface_centroid{0.0, 0.0, 0.0};
  cv::Vec3d surface_geometric_median{0.0, 0.0, 0.0};
  bool surface_geometric_median_converged = false;
  std::size_t surface_geometric_median_iterations = 0U;
  bool raw_measured_aabb_valid = false;
  cv::Vec3d raw_measured_aabb_min{0.0, 0.0, 0.0};
  cv::Vec3d raw_measured_aabb_max{0.0, 0.0, 0.0};
  cv::Vec3d raw_measured_aabb_center{0.0, 0.0, 0.0};
  cv::Vec3d accepted_surface_aabb_min{0.0, 0.0, 0.0};
  cv::Vec3d accepted_surface_aabb_max{0.0, 0.0, 0.0};
  cv::Vec3d accepted_surface_aabb_center{0.0, 0.0, 0.0};
  cv::Vec3d pca_eigenvalues{0.0, 0.0, 0.0};
  cv::Matx33d pca_axes = cv::Matx33d::eye();
  double orientation_confidence = 0.0;
  double normal_observability_score = 0.0;
  double tangent_observability_score = 0.0;
  bool normal_observable = false;
  bool tangent_observable = false;
  bool camera_facing_normal_sign_observable = false;
  SurfletAxisSource normal_axis_source = SurfletAxisSource::kUnknown;
  SurfletAxisSource tangent_axis_source = SurfletAxisSource::kUnknown;
  cv::Vec3d obb_center{0.0, 0.0, 0.0};
  cv::Vec3d obb_size{0.0, 0.0, 0.0};
  double visible_surface_area_m2 = 0.0;
  double camera_projected_area_m2 = 0.0;
  std::size_t visible_surface_triangle_count = 0U;
};

const char * semantic_surflet_support_policy_identity();

struct PixelCoordinate
{
  int column = 0;
  int row = 0;
};

struct PixelTriangle
{
  std::array<PixelCoordinate, 3> vertices;
};

std::vector<PixelTriangle> surface_triangles(
  const cv::Mat & depth, const DepthContinuityPolicy & continuity);

Status compute_visible_surface_areas(
  const cv::Mat & depth, const SourcePixelRoi & roi, const CameraCalibration & calibration,
  const DepthContinuityPolicy & continuity, double & visible_surface_area_m2,
  double & camera_projected_area_m2, std::size_t & triangle_count);

struct GeometricMedianResult
{
  cv::Vec3d point{0.0, 0.0, 0.0};
  bool converged = false;
  std::size_t iterations = 0U;
};

Status compute_geometric_median(
  const std::vector<cv::Vec3d> & points, double tolerance_m, std::size_t maximum_iterations,
  GeometricMedianResult & output);

class SemanticSurfletGeometryBuilder final
{
public:
  explicit SemanticSurfletGeometryBuilder(const SemanticSurfletGeometryConfig & config);

  Status build(
    const cv::Mat & source_rgb, const cv::Mat & compact_eroded_mask,
    const cv::Mat & source_depth_u16, const SourcePixelRoi & roi,
    const CameraCalibration & calibration, float depth_scale_m,
    SemanticSurfletGeometry & output) const;

private:
  SemanticSurfletGeometryConfig config_;
};

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__SEMANTIC_SURFLET_GEOMETRY_H_
