// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_core/semantic_surflet_geometry.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <queue>
#include <vector>

namespace semantic_vision
{
namespace
{

bool valid_depth(float depth_m) { return std::isfinite(depth_m) && depth_m > 0.0F; }

void reject_isolated_depths(
  const cv::Mat & mask, const DepthContinuityPolicy & continuity, cv::Mat & depth)
{
  const cv::Mat source = depth.clone();
  for (int row = 0; row < source.rows; ++row) {
    for (int column = 0; column < source.cols; ++column) {
      const float center = source.at<float>(row, column);
      if (mask.at<std::uint8_t>(row, column) == 0U || !valid_depth(center)) {
        continue;
      }
      int valid_neighbors = 0;
      int continuous_neighbors = 0;
      for (int row_offset = -1; row_offset <= 1; ++row_offset) {
        for (int column_offset = -1; column_offset <= 1; ++column_offset) {
          if (row_offset == 0 && column_offset == 0) {
            continue;
          }
          const int neighbor_row = row + row_offset;
          const int neighbor_column = column + column_offset;
          if (
            neighbor_row < 0 || neighbor_row >= source.rows || neighbor_column < 0 ||
            neighbor_column >= source.cols ||
            mask.at<std::uint8_t>(neighbor_row, neighbor_column) == 0U) {
            continue;
          }
          const float neighbor = source.at<float>(neighbor_row, neighbor_column);
          if (!valid_depth(neighbor)) {
            continue;
          }
          ++valid_neighbors;
          if (continuity.accepts(center, neighbor)) {
            ++continuous_neighbors;
          }
        }
      }
      if (valid_neighbors >= 5 && continuous_neighbors < 2) {
        depth.at<float>(row, column) = std::numeric_limits<float>::quiet_NaN();
      }
    }
  }
}

Status select_dominant_component(
  const cv::Mat & mask, const DepthContinuityPolicy & continuity, std::size_t minimum_points,
  cv::Mat & depth, std::size_t & component_count, std::size_t & accepted_count)
{
  cv::Mat labels(mask.size(), CV_32SC1, cv::Scalar(-1));
  std::vector<std::size_t> component_sizes;
  const std::array<int, 4> row_offsets{-1, 0, 1, 0};
  const std::array<int, 4> column_offsets{0, 1, 0, -1};
  int next_label = 0;

  for (int row = 0; row < mask.rows; ++row) {
    for (int column = 0; column < mask.cols; ++column) {
      if (
        mask.at<std::uint8_t>(row, column) == 0U || !valid_depth(depth.at<float>(row, column)) ||
        labels.at<int>(row, column) >= 0) {
        continue;
      }
      std::queue<cv::Point> pending;
      pending.emplace(column, row);
      labels.at<int>(row, column) = next_label;
      std::size_t size = 0U;
      while (!pending.empty()) {
        const cv::Point point = pending.front();
        pending.pop();
        ++size;
        const float point_depth = depth.at<float>(point.y, point.x);
        for (std::size_t edge = 0U; edge < row_offsets.size(); ++edge) {
          const int neighbor_row = point.y + row_offsets[edge];
          const int neighbor_column = point.x + column_offsets[edge];
          if (
            neighbor_row < 0 || neighbor_row >= mask.rows || neighbor_column < 0 ||
            neighbor_column >= mask.cols ||
            mask.at<std::uint8_t>(neighbor_row, neighbor_column) == 0U ||
            labels.at<int>(neighbor_row, neighbor_column) >= 0) {
            continue;
          }
          const float neighbor_depth = depth.at<float>(neighbor_row, neighbor_column);
          if (!valid_depth(neighbor_depth) || !continuity.accepts(point_depth, neighbor_depth)) {
            continue;
          }
          labels.at<int>(neighbor_row, neighbor_column) = next_label;
          pending.emplace(neighbor_column, neighbor_row);
        }
      }
      component_sizes.push_back(size);
      ++next_label;
    }
  }

  component_count = component_sizes.size();
  if (component_sizes.empty()) {
    accepted_count = 0U;
    return Status::error(StatusCode::kNotFound, "surflet has no valid depth component");
  }
  const auto largest = std::max_element(component_sizes.begin(), component_sizes.end());
  const int dominant_label = static_cast<int>(std::distance(component_sizes.begin(), largest));
  accepted_count = *largest;
  const float nan = std::numeric_limits<float>::quiet_NaN();
  for (int row = 0; row < depth.rows; ++row) {
    for (int column = 0; column < depth.cols; ++column) {
      if (labels.at<int>(row, column) != dominant_label) {
        depth.at<float>(row, column) = nan;
      }
    }
  }
  if (accepted_count < minimum_points) {
    return Status::error(StatusCode::kNotFound, "dominant surflet depth component is too small");
  }
  return Status::ok();
}

}  // namespace

const char * semantic_surflet_support_policy_identity() { return "measured-accepted-only-v1"; }

std::vector<PixelTriangle> surface_triangles(
  const cv::Mat & depth, const DepthContinuityPolicy & continuity)
{
  std::vector<PixelTriangle> triangles;
  if (depth.type() != CV_32FC1 || depth.rows < 2 || depth.cols < 2) {
    return triangles;
  }
  triangles.reserve(static_cast<std::size_t>(2 * (depth.rows - 1) * (depth.cols - 1)));
  for (int row = 0; row + 1 < depth.rows; ++row) {
    for (int column = 0; column + 1 < depth.cols; ++column) {
      const float top_left = depth.at<float>(row, column);
      const float top_right = depth.at<float>(row, column + 1);
      const float bottom_left = depth.at<float>(row + 1, column);
      const float bottom_right = depth.at<float>(row + 1, column + 1);
      if (
        valid_depth(top_left) && valid_depth(top_right) && valid_depth(bottom_left) &&
        continuity.accepts(top_left, top_right) && continuity.accepts(top_left, bottom_left) &&
        continuity.accepts(top_right, bottom_left)) {
        triangles.push_back(PixelTriangle{{
          PixelCoordinate{column, row},
          PixelCoordinate{column + 1, row},
          PixelCoordinate{column, row + 1},
        }});
      }
      if (
        valid_depth(top_right) && valid_depth(bottom_right) && valid_depth(bottom_left) &&
        continuity.accepts(top_right, bottom_right) &&
        continuity.accepts(bottom_right, bottom_left) &&
        continuity.accepts(top_right, bottom_left)) {
        triangles.push_back(PixelTriangle{{
          PixelCoordinate{column + 1, row},
          PixelCoordinate{column + 1, row + 1},
          PixelCoordinate{column, row + 1},
        }});
      }
    }
  }
  return triangles;
}

Status compute_visible_surface_areas(
  const cv::Mat & depth, const SourcePixelRoi & roi, const CameraCalibration & calibration,
  const DepthContinuityPolicy & continuity, double & visible_surface_area_m2,
  double & camera_projected_area_m2, std::size_t & triangle_count)
{
  visible_surface_area_m2 = 0.0;
  camera_projected_area_m2 = 0.0;
  triangle_count = 0U;
  const Status calibration_status = calibration.validate();
  const Status continuity_status = continuity.validate();
  if (
    !calibration_status.is_ok() || !continuity_status.is_ok() || depth.type() != CV_32FC1 ||
    roi.x < 0 || roi.y < 0 || depth.cols != roi.width || depth.rows != roi.height ||
    roi.x + roi.width > calibration.width || roi.y + roi.height > calibration.height) {
    return Status::error(StatusCode::kInvalidArgument, "surface area input is invalid");
  }

  const std::vector<PixelTriangle> triangles = surface_triangles(depth, continuity);
  for (const PixelTriangle & triangle : triangles) {
    std::array<cv::Vec3d, 3> points;
    for (std::size_t index = 0U; index < triangle.vertices.size(); ++index) {
      const PixelCoordinate & pixel = triangle.vertices[index];
      points[index] = calibration.project(
        roi.x + pixel.column, roi.y + pixel.row, depth.at<float>(pixel.row, pixel.column));
    }
    const cv::Vec3d area_vector = 0.5 * (points[1] - points[0]).cross(points[2] - points[0]);
    const double triangle_area = cv::norm(area_vector);
    const double projected_area = std::abs(area_vector[2]);
    if (std::isfinite(triangle_area) && std::isfinite(projected_area)) {
      visible_surface_area_m2 += triangle_area;
      camera_projected_area_m2 += projected_area;
      ++triangle_count;
    }
  }
  if (
    !std::isfinite(visible_surface_area_m2) || visible_surface_area_m2 < 0.0 ||
    !std::isfinite(camera_projected_area_m2) || camera_projected_area_m2 < 0.0) {
    visible_surface_area_m2 = 0.0;
    camera_projected_area_m2 = 0.0;
    triangle_count = 0U;
    return Status::error(
      StatusCode::kInternalError, "visible surface area calculation is not finite");
  }
  return Status::ok();
}

namespace
{

Status component_visible_surface_areas(
  const cv::Mat & depth, const cv::Mat & component_labels, const SourcePixelRoi & roi,
  const CameraCalibration & calibration, const DepthContinuityPolicy & continuity,
  std::vector<double> & visible_areas_m2)
{
  if (component_labels.type() != CV_32SC1 || component_labels.size() != depth.size()) {
    return Status::error(StatusCode::kInvalidArgument, "component area labels are invalid");
  }
  const std::vector<PixelTriangle> triangles = surface_triangles(depth, continuity);
  for (const PixelTriangle & triangle : triangles) {
    const PixelCoordinate & first = triangle.vertices[0];
    const int label = component_labels.at<int>(first.row, first.column);
    if (label < 0 || static_cast<std::size_t>(label) >= visible_areas_m2.size()) {
      continue;
    }
    bool same_component = true;
    std::array<cv::Vec3d, 3> points;
    for (std::size_t index = 0U; index < triangle.vertices.size(); ++index) {
      const PixelCoordinate & pixel = triangle.vertices[index];
      same_component = same_component && component_labels.at<int>(pixel.row, pixel.column) == label;
      points[index] = calibration.project(
        roi.x + pixel.column, roi.y + pixel.row, depth.at<float>(pixel.row, pixel.column));
    }
    if (same_component) {
      visible_areas_m2[static_cast<std::size_t>(label)] +=
        cv::norm(0.5 * (points[1] - points[0]).cross(points[2] - points[0]));
    }
  }
  return Status::ok();
}

}  // namespace

Status compute_geometric_median(
  const std::vector<cv::Vec3d> & points, const double tolerance_m,
  const std::size_t maximum_iterations, GeometricMedianResult & output)
{
  output = GeometricMedianResult();
  if (
    points.empty() || !std::isfinite(tolerance_m) || tolerance_m <= 0.0 ||
    maximum_iterations == 0U) {
    return Status::error(StatusCode::kInvalidArgument, "geometric median input is invalid");
  }
  cv::Vec3d current(0.0, 0.0, 0.0);
  for (const cv::Vec3d & point : points) {
    if (!std::isfinite(point[0]) || !std::isfinite(point[1]) || !std::isfinite(point[2])) {
      return Status::error(StatusCode::kInvalidArgument, "geometric median point is not finite");
    }
    current += point;
  }
  current *= 1.0 / static_cast<double>(points.size());

  constexpr double kCoincidentEpsilonM = 1.0e-15;
  for (std::size_t iteration = 1U; iteration <= maximum_iterations; ++iteration) {
    cv::Vec3d weighted_sum(0.0, 0.0, 0.0);
    double inverse_distance_sum = 0.0;
    std::size_t coincident_count = 0U;
    for (const cv::Vec3d & point : points) {
      const cv::Vec3d delta = point - current;
      const double distance = cv::norm(delta);
      if (distance <= kCoincidentEpsilonM) {
        ++coincident_count;
        continue;
      }
      const double inverse_distance = 1.0 / distance;
      weighted_sum += point * inverse_distance;
      inverse_distance_sum += inverse_distance;
    }

    if (coincident_count == points.size()) {
      output.point = current;
      output.converged = true;
      output.iterations = iteration - 1U;
      return Status::ok();
    }
    if (inverse_distance_sum <= 0.0 || !std::isfinite(inverse_distance_sum)) {
      return Status::error(StatusCode::kInternalError, "geometric median weights are invalid");
    }

    cv::Vec3d next = weighted_sum / inverse_distance_sum;
    if (coincident_count > 0U) {
      cv::Vec3d residual(0.0, 0.0, 0.0);
      for (const cv::Vec3d & point : points) {
        const cv::Vec3d delta = point - current;
        const double distance = cv::norm(delta);
        if (distance > kCoincidentEpsilonM) {
          residual += delta * (1.0 / distance);
        }
      }
      const double residual_norm = cv::norm(residual);
      if (residual_norm <= static_cast<double>(coincident_count)) {
        output.point = current;
        output.converged = true;
        output.iterations = iteration - 1U;
        return Status::ok();
      }
      const double away_fraction = 1.0 - static_cast<double>(coincident_count) / residual_norm;
      next = away_fraction * next + (1.0 - away_fraction) * current;
    }

    output.point = next;
    output.iterations = iteration;
    if (cv::norm(next - current) <= tolerance_m) {
      output.converged = true;
      return Status::ok();
    }
    current = next;
  }
  return Status::ok();
}

Status CameraCalibration::validate() const
{
  if (
    width <= 0 || height <= 0 || !std::isfinite(fx) || !std::isfinite(fy) || !std::isfinite(cx) ||
    !std::isfinite(cy) || fx <= 0.0 || fy <= 0.0) {
    return Status::error(StatusCode::kInvalidArgument, "camera calibration is invalid");
  }
  return Status::ok();
}

cv::Vec3d CameraCalibration::project(int column, int row, float depth_m) const
{
  const double depth = static_cast<double>(depth_m);
  return cv::Vec3d(
    (static_cast<double>(column) - cx) * depth / fx, (static_cast<double>(row) - cy) * depth / fy,
    depth);
}

Status DepthContinuityPolicy::validate() const
{
  if (
    !std::isfinite(absolute_floor_m) || !std::isfinite(inverse_depth_jump_m_inv) ||
    absolute_floor_m < 0.0F || inverse_depth_jump_m_inv < 0.0F) {
    return Status::error(StatusCode::kInvalidArgument, "depth continuity policy is invalid");
  }
  return Status::ok();
}

bool DepthContinuityPolicy::accepts(float first_depth_m, float second_depth_m) const
{
  if (!valid_depth(first_depth_m) || !valid_depth(second_depth_m)) {
    return false;
  }
  const float threshold =
    absolute_floor_m + inverse_depth_jump_m_inv * first_depth_m * second_depth_m;
  return std::abs(first_depth_m - second_depth_m) <= threshold;
}

Status MeasuredSupportGraphConfig::validate() const
{
  if (
    erosion_layers < 0 || erosion_layers > 64 || !std::isfinite(maximum_depth_jump_m) ||
    maximum_depth_jump_m < 0.001 || maximum_depth_jump_m > 0.05) {
    return Status::error(StatusCode::kInvalidArgument, "measured support graph config is invalid");
  }
  return Status::ok();
}

Status build_measured_support_graph(
  const cv::Mat & mask, const cv::Mat & measured_depth, const MeasuredSupportGraphConfig & config,
  MeasuredSupportGraphResult & output)
{
  output = MeasuredSupportGraphResult();
  if (
    mask.empty() || mask.type() != CV_8UC1 || measured_depth.type() != CV_32FC1 ||
    mask.size() != measured_depth.size()) {
    return Status::error(StatusCode::kInvalidArgument, "measured support graph input is invalid");
  }
  const Status config_status = config.validate();
  if (!config_status.is_ok()) {
    return config_status;
  }

  const std::array<int, 8> row_offsets{-1, -1, 0, 1, 1, 1, 0, -1};
  const std::array<int, 8> column_offsets{0, 1, 1, 1, 0, -1, -1, -1};
  const std::array<int, 4> unique_directions{2, 3, 4, 5};
  const std::array<int, 4> cardinal_directions{0, 2, 4, 6};
  cv::Mat links(mask.size(), CV_8UC1, cv::Scalar(0));
  cv::Mat valid_mask(mask.size(), CV_8UC1, cv::Scalar(0));

  for (int row = 0; row < mask.rows; ++row) {
    for (int column = 0; column < mask.cols; ++column) {
      const float depth = measured_depth.at<float>(row, column);
      if (mask.at<std::uint8_t>(row, column) == 0U || !valid_depth(depth)) {
        continue;
      }
      valid_mask.at<std::uint8_t>(row, column) = 1U;
      ++output.valid_node_count;
    }
  }

  for (int row = 0; row < mask.rows; ++row) {
    for (int column = 0; column < mask.cols; ++column) {
      if (valid_mask.at<std::uint8_t>(row, column) == 0U) {
        continue;
      }
      const float depth = measured_depth.at<float>(row, column);
      for (const int direction : unique_directions) {
        const int neighbor_row = row + row_offsets[direction];
        const int neighbor_column = column + column_offsets[direction];
        if (
          neighbor_row < 0 || neighbor_row >= mask.rows || neighbor_column < 0 ||
          neighbor_column >= mask.cols ||
          valid_mask.at<std::uint8_t>(neighbor_row, neighbor_column) == 0U) {
          continue;
        }
        const float neighbor_depth = measured_depth.at<float>(neighbor_row, neighbor_column);
        if (
          std::abs(static_cast<double>(depth) - static_cast<double>(neighbor_depth)) >
          config.maximum_depth_jump_m) {
          continue;
        }
        const int opposite = (direction + 4) % 8;
        links.at<std::uint8_t>(row, column) |= static_cast<std::uint8_t>(1U << direction);
        links.at<std::uint8_t>(neighbor_row, neighbor_column) |=
          static_cast<std::uint8_t>(1U << opposite);
        ++output.accepted_edge_count;
      }
    }
  }

  output.boundary_mask = cv::Mat::zeros(mask.size(), CV_8UC1);
  output.topological_distance = cv::Mat(mask.size(), CV_32SC1, cv::Scalar(-1));
  std::queue<cv::Point> pending;
  for (int row = 0; row < mask.rows; ++row) {
    for (int column = 0; column < mask.cols; ++column) {
      if (
        valid_mask.at<std::uint8_t>(row, column) == 0U ||
        links.at<std::uint8_t>(row, column) == 0xFFU) {
        continue;
      }
      output.boundary_mask.at<std::uint8_t>(row, column) = 1U;
      output.topological_distance.at<int>(row, column) = 0;
      pending.emplace(column, row);
      ++output.boundary_node_count;
    }
  }
  while (!pending.empty()) {
    const cv::Point point = pending.front();
    pending.pop();
    const int distance = output.topological_distance.at<int>(point.y, point.x);
    const std::uint8_t point_links = links.at<std::uint8_t>(point.y, point.x);
    for (int direction = 0; direction < 8; ++direction) {
      if ((point_links & static_cast<std::uint8_t>(1U << direction)) == 0U) {
        continue;
      }
      const int neighbor_row = point.y + row_offsets[direction];
      const int neighbor_column = point.x + column_offsets[direction];
      int & neighbor_distance = output.topological_distance.at<int>(neighbor_row, neighbor_column);
      if (neighbor_distance >= 0) {
        continue;
      }
      neighbor_distance = distance + 1;
      pending.emplace(neighbor_column, neighbor_row);
    }
  }

  output.eroded_mask = cv::Mat::zeros(mask.size(), CV_8UC1);
  for (int row = 0; row < mask.rows; ++row) {
    for (int column = 0; column < mask.cols; ++column) {
      const int distance = output.topological_distance.at<int>(row, column);
      if (distance >= config.erosion_layers) {
        output.eroded_mask.at<std::uint8_t>(row, column) = 1U;
        ++output.eroded_node_count;
      }
    }
  }

  output.component_labels = cv::Mat(mask.size(), CV_32SC1, cv::Scalar(-1));
  int next_label = 0;
  for (int row = 0; row < mask.rows; ++row) {
    for (int column = 0; column < mask.cols; ++column) {
      if (
        output.eroded_mask.at<std::uint8_t>(row, column) == 0U ||
        output.component_labels.at<int>(row, column) >= 0) {
        continue;
      }
      std::queue<cv::Point> component;
      component.emplace(column, row);
      output.component_labels.at<int>(row, column) = next_label;
      std::size_t size = 0U;
      while (!component.empty()) {
        const cv::Point point = component.front();
        component.pop();
        ++size;
        const std::uint8_t point_links = links.at<std::uint8_t>(point.y, point.x);
        for (const int direction : cardinal_directions) {
          if ((point_links & static_cast<std::uint8_t>(1U << direction)) == 0U) {
            continue;
          }
          const int neighbor_row = point.y + row_offsets[direction];
          const int neighbor_column = point.x + column_offsets[direction];
          if (
            output.eroded_mask.at<std::uint8_t>(neighbor_row, neighbor_column) == 0U ||
            output.component_labels.at<int>(neighbor_row, neighbor_column) >= 0) {
            continue;
          }
          output.component_labels.at<int>(neighbor_row, neighbor_column) = next_label;
          component.emplace(neighbor_column, neighbor_row);
        }
      }
      output.component_sizes.push_back(size);
      ++next_label;
    }
  }

  output.component_count = output.component_sizes.size();
  output.dominant_mask = cv::Mat::zeros(mask.size(), CV_8UC1);
  if (output.component_sizes.empty()) {
    return Status::ok();
  }
  const auto largest =
    std::max_element(output.component_sizes.begin(), output.component_sizes.end());
  const int dominant_label =
    static_cast<int>(std::distance(output.component_sizes.begin(), largest));
  output.dominant_node_count = *largest;
  for (int row = 0; row < mask.rows; ++row) {
    for (int column = 0; column < mask.cols; ++column) {
      if (output.component_labels.at<int>(row, column) == dominant_label) {
        output.dominant_mask.at<std::uint8_t>(row, column) = 1U;
      }
    }
  }
  return Status::ok();
}

Status SemanticSurfletGeometryConfig::validate() const
{
  const Status continuity_status = continuity.validate();
  if (!continuity_status.is_ok()) {
    return continuity_status;
  }
  const Status graph_status = support_graph.validate();
  if (!graph_status.is_ok()) {
    return graph_status;
  }
  if (
    minimum_component_points < 3U || !std::isfinite(minimum_component_surface_area_m2) ||
    minimum_component_surface_area_m2 < 0.0 || !std::isfinite(pca_normal_observability_ratio) ||
    pca_normal_observability_ratio < 0.0 || pca_normal_observability_ratio > 1.0 ||
    !std::isfinite(pca_degeneracy_ratio) || pca_degeneracy_ratio < 0.0 ||
    pca_degeneracy_ratio > 1.0) {
    return Status::error(
      StatusCode::kInvalidArgument,
      "surflet component criteria or PCA observability ratio is invalid");
  }
  return Status::ok();
}

SemanticSurfletGeometryBuilder::SemanticSurfletGeometryBuilder(
  const SemanticSurfletGeometryConfig & config)
: config_(config)
{
}

Status SemanticSurfletGeometryBuilder::build(
  const cv::Mat & source_rgb, const cv::Mat & compact_eroded_mask, const cv::Mat & source_depth_u16,
  const SourcePixelRoi & roi, const CameraCalibration & calibration, float depth_scale_m,
  SemanticSurfletGeometry & output) const
{
  output = SemanticSurfletGeometry();
  const Status config_status = config_.validate();
  if (!config_status.is_ok()) {
    return config_status;
  }
  const Status calibration_status = calibration.validate();
  if (!calibration_status.is_ok()) {
    return calibration_status;
  }
  if (
    source_rgb.type() != CV_8UC3 || compact_eroded_mask.type() != CV_8UC1 ||
    source_depth_u16.type() != CV_16UC1 || source_rgb.size() != source_depth_u16.size() ||
    compact_eroded_mask.cols != roi.width || compact_eroded_mask.rows != roi.height ||
    source_rgb.cols != calibration.width || source_rgb.rows != calibration.height || roi.x < 0 ||
    roi.y < 0 || roi.width <= 0 || roi.height <= 0 || roi.x > source_rgb.cols - roi.width ||
    roi.y > source_rgb.rows - roi.height || !std::isfinite(depth_scale_m) ||
    depth_scale_m <= 0.0F) {
    return Status::error(
      StatusCode::kInvalidArgument,
      "surflet source images, ROI, calibration, or depth scale are invalid");
  }

  constexpr int evidence_halo_pixels = 2;
  const int evidence_x = std::max(0, roi.x - evidence_halo_pixels);
  const int evidence_y = std::max(0, roi.y - evidence_halo_pixels);
  const int evidence_right = std::min(source_rgb.cols, roi.x + roi.width + evidence_halo_pixels);
  const int evidence_bottom = std::min(source_rgb.rows, roi.y + roi.height + evidence_halo_pixels);
  const cv::Rect evidence_rectangle(
    evidence_x, evidence_y, evidence_right - evidence_x, evidence_bottom - evidence_y);
  const cv::Rect evidence_support_rectangle(
    roi.x - evidence_x, roi.y - evidence_y, roi.width, roi.height);
  output.evidence_roi = SourcePixelRoi{
    evidence_rectangle.x, evidence_rectangle.y, evidence_rectangle.width,
    evidence_rectangle.height};
  output.rgb_patch = source_rgb(evidence_rectangle).clone();
  const int padded_x = roi.x;
  const int padded_y = roi.y;
  const int padded_right = roi.x + roi.width;
  const int padded_bottom = roi.y + roi.height;
  const cv::Rect padded_rectangle(
    padded_x, padded_y, padded_right - padded_x, padded_bottom - padded_y);
  const cv::Rect crop_rectangle(roi.x - padded_x, roi.y - padded_y, roi.width, roi.height);
  cv::Mat processing_mask(padded_rectangle.size(), CV_8UC1, cv::Scalar(0));
  cv::Mat compact_binary;
  cv::compare(compact_eroded_mask, 0, compact_binary, cv::CMP_GT);
  compact_binary /= 255;
  compact_binary.copyTo(processing_mask(crop_rectangle));
  cv::Mat processing_raw_depth(
    padded_rectangle.size(), CV_32FC1, cv::Scalar(std::numeric_limits<float>::quiet_NaN()));
  for (int row = 0; row < padded_rectangle.height; ++row) {
    for (int column = 0; column < padded_rectangle.width; ++column) {
      if (processing_mask.at<std::uint8_t>(row, column) == 0U) {
        continue;
      }
      ++output.mask_pixel_count;
      const std::uint16_t raw =
        source_depth_u16.at<std::uint16_t>(padded_y + row, padded_x + column);
      if (raw == 0U) {
        continue;
      }
      processing_raw_depth.at<float>(row, column) = static_cast<float>(raw) * depth_scale_m;
      ++output.raw_depth_valid_count;
    }
  }
  cv::Mat measured_valid_mask;
  cv::compare(processing_raw_depth, processing_raw_depth, measured_valid_mask, cv::CMP_EQ);
  measured_valid_mask /= 255;
  for (int row = 0; row < processing_raw_depth.rows; ++row) {
    for (int column = 0; column < processing_raw_depth.cols; ++column) {
      const float depth_m = processing_raw_depth.at<float>(row, column);
      if (!valid_depth(depth_m)) {
        continue;
      }
      const cv::Vec3d point = calibration.project(padded_x + column, padded_y + row, depth_m);
      if (!output.raw_measured_aabb_valid) {
        output.raw_measured_aabb_min = point;
        output.raw_measured_aabb_max = point;
        output.raw_measured_aabb_valid = true;
        continue;
      }
      for (int axis = 0; axis < 3; ++axis) {
        output.raw_measured_aabb_min[axis] =
          std::min(output.raw_measured_aabb_min[axis], point[axis]);
        output.raw_measured_aabb_max[axis] =
          std::max(output.raw_measured_aabb_max[axis], point[axis]);
      }
    }
  }
  if (output.raw_measured_aabb_valid) {
    output.raw_measured_aabb_center =
      0.5 * (output.raw_measured_aabb_min + output.raw_measured_aabb_max);
  }

  const float nan = std::numeric_limits<float>::quiet_NaN();
  cv::Mat processing_depth = processing_raw_depth.clone();
  cv::Mat local_support_mask;
  cv::Mat rejection_reason = cv::Mat::zeros(processing_mask.size(), CV_8UC1);
  Status component_status;
  if (config_.support_graph.erosion_layers > 0) {
    MeasuredSupportGraphResult graph;
    const Status graph_status = build_measured_support_graph(
      processing_mask, processing_raw_depth, config_.support_graph, graph);
    if (!graph_status.is_ok()) {
      return graph_status;
    }
    local_support_mask = graph.eroded_mask;
    output.local_support_count = graph.eroded_node_count;
    output.component_count = graph.component_count;
    std::vector<double> component_visible_areas_m2(graph.component_sizes.size(), 0.0);
    const Status area_status = component_visible_surface_areas(
      processing_raw_depth, graph.component_labels,
      SourcePixelRoi{padded_x, padded_y, padded_rectangle.width, padded_rectangle.height},
      calibration, config_.continuity, component_visible_areas_m2);
    if (!area_status.is_ok()) {
      return area_status;
    }
    cv::Mat retained_component_mask = cv::Mat::zeros(processing_mask.size(), CV_8UC1);
    for (int row = 0; row < processing_mask.rows; ++row) {
      for (int column = 0; column < processing_mask.cols; ++column) {
        const int label = graph.component_labels.at<int>(row, column);
        if (
          label >= 0 &&
          graph.component_sizes[static_cast<std::size_t>(label)] >=
            config_.minimum_component_points &&
          component_visible_areas_m2[static_cast<std::size_t>(label)] >=
            config_.minimum_component_surface_area_m2) {
          retained_component_mask.at<std::uint8_t>(row, column) = 1U;
          ++output.accepted_image_area_px2;
        }
      }
    }
    for (int row = 0; row < processing_mask.rows; ++row) {
      for (int column = 0; column < processing_mask.cols; ++column) {
        if (measured_valid_mask.at<std::uint8_t>(row, column) == 0U) {
          continue;
        }
        if (graph.eroded_mask.at<std::uint8_t>(row, column) == 0U) {
          rejection_reason.at<std::uint8_t>(row, column) =
            static_cast<std::uint8_t>(SemanticSurfletRejectionReason::kGraphErosion);
        } else if (retained_component_mask.at<std::uint8_t>(row, column) == 0U) {
          rejection_reason.at<std::uint8_t>(row, column) =
            static_cast<std::uint8_t>(SemanticSurfletRejectionReason::kComponentTooSmall);
        }
      }
    }
    processing_depth.setTo(nan, retained_component_mask == 0);
    if (output.accepted_image_area_px2 == 0U) {
      component_status =
        Status::error(StatusCode::kNotFound, "surflet graph erosion has no valid depth component");
    }
  } else {
    reject_isolated_depths(processing_mask, config_.continuity, processing_depth);
    cv::compare(processing_depth, processing_depth, local_support_mask, cv::CMP_EQ);
    local_support_mask /= 255;
    output.local_support_count = static_cast<std::size_t>(cv::countNonZero(local_support_mask));
    component_status = select_dominant_component(
      processing_mask, config_.continuity, config_.minimum_component_points, processing_depth,
      output.component_count, output.accepted_image_area_px2);
  }
  cv::Mat accepted_mask;
  cv::compare(processing_depth, processing_depth, accepted_mask, cv::CMP_EQ);
  accepted_mask /= 255;
  cv::Mat support_state = cv::Mat::zeros(processing_mask.size(), CV_8UC1);
  for (int row = 0; row < processing_mask.rows; ++row) {
    for (int column = 0; column < processing_mask.cols; ++column) {
      if (processing_mask.at<std::uint8_t>(row, column) == 0U) {
        continue;
      }
      if (measured_valid_mask.at<std::uint8_t>(row, column) != 0U) {
        if (accepted_mask.at<std::uint8_t>(row, column) != 0U) {
          support_state.at<std::uint8_t>(row, column) =
            static_cast<std::uint8_t>(SemanticSurfletSupportState::kAcceptedMeasuredDepth);
        } else {
          const std::uint8_t reason = rejection_reason.at<std::uint8_t>(row, column);
          if (reason == static_cast<std::uint8_t>(SemanticSurfletRejectionReason::kGraphErosion)) {
            support_state.at<std::uint8_t>(row, column) = static_cast<std::uint8_t>(
              SemanticSurfletSupportState::kMeasuredDepthRejectedGraphErosion);
          } else if (
            reason ==
            static_cast<std::uint8_t>(SemanticSurfletRejectionReason::kComponentTooSmall)) {
            support_state.at<std::uint8_t>(row, column) = static_cast<std::uint8_t>(
              SemanticSurfletSupportState::kMeasuredDepthRejectedComponentTooSmall);
          } else {
            support_state.at<std::uint8_t>(row, column) = static_cast<std::uint8_t>(
              SemanticSurfletSupportState::kMeasuredDepthRejectedLegacyPolicy);
          }
          ++output.rejected_point_count;
        }
      } else {
        support_state.at<std::uint8_t>(row, column) =
          static_cast<std::uint8_t>(SemanticSurfletSupportState::kMissingDepthUnresolved);
        ++output.missing_depth_count;
      }
    }
  }

  output.support_state_patch = cv::Mat::zeros(evidence_rectangle.size(), CV_8UC1);
  support_state(crop_rectangle).copyTo(output.support_state_patch(evidence_support_rectangle));
  output.accepted_depth_patch = cv::Mat::zeros(evidence_rectangle.size(), CV_16UC1);
  const cv::Mat filtered_depth_m = processing_depth(crop_rectangle);
  cv::Mat accepted_depth_mm;
  filtered_depth_m.convertTo(accepted_depth_mm, CV_16UC1, 1000.0);
  accepted_depth_mm.setTo(0, accepted_mask(crop_rectangle) == 0);
  accepted_depth_mm.copyTo(output.accepted_depth_patch(evidence_support_rectangle));
  cv::Mat accepted_depth_m;
  accepted_depth_mm.convertTo(accepted_depth_m, CV_32FC1, 0.001);
  output.depth_valid_fraction = output.mask_pixel_count == 0U
                                  ? 0.0
                                  : static_cast<double>(output.raw_depth_valid_count) /
                                      static_cast<double>(output.mask_pixel_count);
  output.dominant_component_fraction = output.local_support_count == 0U
                                         ? 0.0
                                         : static_cast<double>(output.accepted_image_area_px2) /
                                             static_cast<double>(output.local_support_count);
  if (!component_status.is_ok()) {
    return component_status;
  }
  const Status area_status = compute_visible_surface_areas(
    accepted_depth_m, roi, calibration, config_.continuity, output.visible_surface_area_m2,
    output.camera_projected_area_m2, output.visible_surface_triangle_count);
  if (!area_status.is_ok()) {
    return area_status;
  }

  std::vector<cv::Vec3d> points;
  points.reserve(output.accepted_image_area_px2);
  for (int row = 0; row < accepted_depth_m.rows; ++row) {
    for (int column = 0; column < accepted_depth_m.cols; ++column) {
      const float depth_m = accepted_depth_m.at<float>(row, column);
      if (valid_depth(depth_m)) {
        points.push_back(calibration.project(roi.x + column, roi.y + row, depth_m));
      }
    }
  }
  output.accepted_surface_aabb_min = points.front();
  output.accepted_surface_aabb_max = points.front();
  for (const cv::Vec3d & point : points) {
    for (int axis = 0; axis < 3; ++axis) {
      output.accepted_surface_aabb_min[axis] =
        std::min(output.accepted_surface_aabb_min[axis], point[axis]);
      output.accepted_surface_aabb_max[axis] =
        std::max(output.accepted_surface_aabb_max[axis], point[axis]);
    }
  }
  SurfletPointMoments moments;
  const Status moments_status = accumulate_unweighted_point_moments(points, moments);
  if (!moments_status.is_ok()) {
    return moments_status;
  }
  output.arithmetic_surface_centroid = moments.center;
  output.accepted_surface_aabb_center =
    0.5 * (output.accepted_surface_aabb_min + output.accepted_surface_aabb_max);
  const double accepted_aabb_diagonal =
    cv::norm(output.accepted_surface_aabb_max - output.accepted_surface_aabb_min);
  const double median_tolerance_m = std::max(1.0e-6, 1.0e-5 * accepted_aabb_diagonal);
  GeometricMedianResult median;
  const Status median_status = compute_geometric_median(points, median_tolerance_m, 64U, median);
  if (!median_status.is_ok()) {
    return median_status;
  }
  output.surface_geometric_median = median.point;
  output.surface_geometric_median_converged = median.converged;
  output.surface_geometric_median_iterations = median.iterations;

  SemanticSurfletFrameConfig frame_config;
  frame_config.normal_observability_threshold = config_.pca_normal_observability_ratio;
  frame_config.tangent_observability_threshold = config_.pca_degeneracy_ratio;
  SemanticSurfletFrame frame;
  const Status frame_status =
    estimate_semantic_surflet_frame(points, moments, cv::Vec3d(0.0, 0.0, 0.0), frame_config, frame);
  if (!frame_status.is_ok()) {
    return frame_status;
  }
  output.pca_eigenvalues = frame.eigenvalues;
  output.pca_axes = frame.axes;
  output.normal_observability_score = frame.normal_observability_score;
  output.tangent_observability_score = frame.tangent_observability_score;
  output.orientation_confidence =
    std::min(frame.normal_observability_score, frame.tangent_observability_score);
  output.normal_observable = frame.normal_observable;
  output.tangent_observable = frame.tangent_observable;
  output.camera_facing_normal_sign_observable = frame.camera_facing_normal_sign_observable;
  output.normal_axis_source = frame.normal_axis_source;
  output.tangent_axis_source = frame.tangent_axis_source;
  output.obb_size = frame.obb_size;
  output.obb_center = frame.obb_center;
  return Status::ok();
}

}  // namespace semantic_vision
