// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_ROS__SEMANTIC_SURFLET_REJECTION_RENDERER_H_
#define SEMANTIC_VISION_ROS__SEMANTIC_SURFLET_REJECTION_RENDERER_H_

#include <cstddef>
#include <opencv2/core/mat.hpp>
#include <semantic_vision_msgs/msg/semantic_surflet_array.hpp>

#include "semantic_vision_core/stable_palette.h"
#include "semantic_vision_core/status.h"

namespace semantic_vision
{

struct SemanticSurfletRejectionRenderOptions
{
  float support_alpha = 0.55F;
  float source_support_alpha = 0.10F;

  Status validate() const;
};

struct SemanticSurfletRejectionRenderStats
{
  std::size_t source_support_pixels = 0U;
  std::size_t accepted_pixels = 0U;
  std::size_t graph_rejected_pixels = 0U;
  std::size_t non_dominant_pixels = 0U;
  std::size_t component_too_small_pixels = 0U;
  std::size_t legacy_rejected_pixels = 0U;
  std::size_t imputed_pixels = 0U;
};

class SemanticSurfletRejectionRenderer final
{
public:
  Status apply(
    const semantic_vision_msgs::msg::SemanticSurfletArray & array, const StablePalette & palette,
    const SemanticSurfletRejectionRenderOptions & options, cv::Mat & rgb_image,
    SemanticSurfletRejectionRenderStats & stats) const;
};

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_ROS__SEMANTIC_SURFLET_REJECTION_RENDERER_H_
