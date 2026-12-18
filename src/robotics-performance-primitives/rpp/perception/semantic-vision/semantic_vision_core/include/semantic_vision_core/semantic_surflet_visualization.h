// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__SEMANTIC_SURFLET_VISUALIZATION_H_
#define SEMANTIC_VISION_CORE__SEMANTIC_SURFLET_VISUALIZATION_H_

#include <cstddef>
#include <vector>

#include "semantic_vision_core/source_pixel_roi.h"
#include "semantic_vision_core/status.h"

namespace semantic_vision
{

struct SemanticSurfletVisualizationStyle
{
  double axis_length_m = 0.045;
  double axis_line_width_scale = 0.25;
  double axis_base_line_width = 0.004;
  double camera_ray_line_width = 0.0005;
  double camera_ray_dash_length_m = 0.01;
  double camera_ray_gap_length_m = 0.005;
  double accepted_aabb_dash_length_m = 0.002;
  double accepted_aabb_gap_length_m = 0.001;
  double marker_lifetime_s = 2.0;

  Status validate() const;
};

struct SemanticSurfletVisualPoint
{
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

struct SemanticSurfletVisualColor
{
  float red = 0.0F;
  float green = 0.0F;
  float blue = 0.0F;
  float alpha = 1.0F;
};

SemanticSurfletVisualColor containment_aabb_color(
  SourceImageContainment containment, bool surface_area_too_small);

double compute_pca_axis_line_width(double base_line_width, double line_width_scale);

void append_dashed_line_segments(
  std::vector<SemanticSurfletVisualPoint> & points, double origin_x, double origin_y,
  double origin_z, double end_x, double end_y, double end_z, double dash_length_m,
  double gap_length_m);

bool push_bounded_queue(std::size_t queue_size, std::size_t queue_capacity);

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__SEMANTIC_SURFLET_VISUALIZATION_H_
