// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_core/semantic_surflet_visualization.h"

#include <algorithm>
#include <cmath>

namespace semantic_vision
{

SemanticSurfletVisualColor containment_aabb_color(
  const SourceImageContainment containment, const bool surface_area_too_small)
{
  if (surface_area_too_small) {
    return SemanticSurfletVisualColor{0.65F, 0.65F, 0.65F, 0.18F};
  }
  switch (containment) {
    case SourceImageContainment::kFullyContained:
      return SemanticSurfletVisualColor{0.10F, 1.0F, 0.15F, 0.50F};
    case SourceImageContainment::kNearBorder:
      return SemanticSurfletVisualColor{1.0F, 0.78F, 0.0F, 0.50F};
    case SourceImageContainment::kClipped:
      return SemanticSurfletVisualColor{1.0F, 0.08F, 0.08F, 0.50F};
    default:
      return SemanticSurfletVisualColor{1.0F, 1.0F, 1.0F, 0.50F};
  }
}

Status SemanticSurfletVisualizationStyle::validate() const
{
  if (
    !std::isfinite(axis_length_m) || axis_length_m <= 0.0 ||
    !std::isfinite(axis_line_width_scale) || axis_line_width_scale <= 0.0 ||
    !std::isfinite(axis_base_line_width) || axis_base_line_width <= 0.0 ||
    !std::isfinite(camera_ray_line_width) || camera_ray_line_width <= 0.0 ||
    !std::isfinite(camera_ray_dash_length_m) || camera_ray_dash_length_m <= 0.0 ||
    !std::isfinite(camera_ray_gap_length_m) || camera_ray_gap_length_m < 0.0 ||
    !std::isfinite(accepted_aabb_dash_length_m) || accepted_aabb_dash_length_m <= 0.0 ||
    !std::isfinite(accepted_aabb_gap_length_m) || accepted_aabb_gap_length_m < 0.0 ||
    !std::isfinite(marker_lifetime_s) || marker_lifetime_s <= 0.0 || marker_lifetime_s > 5.0) {
    return Status::error(StatusCode::kInvalidArgument, "surflet visualization style is invalid");
  }
  return Status::ok();
}

double compute_pca_axis_line_width(const double base_line_width, const double line_width_scale)
{
  return base_line_width * line_width_scale;
}

void append_dashed_line_segments(
  std::vector<SemanticSurfletVisualPoint> & points, const double origin_x, const double origin_y,
  const double origin_z, const double end_x, const double end_y, const double end_z,
  const double dash_length_m, const double gap_length_m)
{
  const double delta_x = end_x - origin_x;
  const double delta_y = end_y - origin_y;
  const double delta_z = end_z - origin_z;
  const double total_length = std::sqrt(delta_x * delta_x + delta_y * delta_y + delta_z * delta_z);
  if (total_length <= 1.0e-12) {
    return;
  }
  const double direction_x = delta_x / total_length;
  const double direction_y = delta_y / total_length;
  const double direction_z = delta_z / total_length;
  const double step = dash_length_m + gap_length_m;
  for (double start = 0.0; start < total_length; start += step) {
    const double end_distance = std::min(start + dash_length_m, total_length);
    SemanticSurfletVisualPoint first;
    first.x = origin_x + direction_x * start;
    first.y = origin_y + direction_y * start;
    first.z = origin_z + direction_z * start;
    SemanticSurfletVisualPoint second;
    second.x = origin_x + direction_x * end_distance;
    second.y = origin_y + direction_y * end_distance;
    second.z = origin_z + direction_z * end_distance;
    points.push_back(first);
    points.push_back(second);
  }
}

bool push_bounded_queue(const std::size_t queue_size, const std::size_t queue_capacity)
{
  return queue_size < queue_capacity;
}

}  // namespace semantic_vision
