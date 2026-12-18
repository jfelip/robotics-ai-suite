// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__SOURCE_PIXEL_ROI_H_
#define SEMANTIC_VISION_CORE__SOURCE_PIXEL_ROI_H_

#include <opencv2/core.hpp>

#include "semantic_vision_core/inference_types.h"
#include "semantic_vision_core/status.h"

namespace semantic_vision
{

struct SourcePixelRoi
{
  int x = 0;
  int y = 0;
  int width = 0;
  int height = 0;
};

enum class SourceImageContainment
{
  kUnknown = 0,
  kFullyContained = 1,
  kNearBorder = 2,
  kClipped = 3,
};

struct SourceMaskContainment
{
  SourceImageContainment containment = SourceImageContainment::kUnknown;
  int minimum_border_distance_pixels = -1;
};

Status make_source_pixel_roi(
  const SourceBox & source_box, int source_width, int source_height, SourcePixelRoi & output);

Status expand_compact_source_mask(
  const cv::Mat & compact_source_mask, const SourcePixelRoi & roi, int source_width,
  int source_height, cv::Mat & output);

Status classify_source_mask_containment(
  const cv::Mat & compact_source_mask, const SourcePixelRoi & roi, int source_width,
  int source_height, int border_margin_pixels, SourceImageContainment & output);

Status measure_source_mask_containment(
  const cv::Mat & compact_source_mask, const SourcePixelRoi & roi, int source_width,
  int source_height, int border_margin_pixels, SourceMaskContainment & output);

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__SOURCE_PIXEL_ROI_H_
