// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__MULTIVIEW_OBJECT_COLOR_H_
#define SEMANTIC_VISION_CORE__MULTIVIEW_OBJECT_COLOR_H_

#include <cstdint>
#include <opencv2/core.hpp>
#include <string>

#include "semantic_vision_core/multiview_object_hypothesis.h"
#include "semantic_vision_core/status.h"

namespace semantic_vision
{

struct MultiviewObjectColor
{
  std::string name = "unknown";
  cv::Vec3b rgb{0U, 0U, 0U};
  float confidence = 0.0F;
  std::uint32_t sample_count = 0U;
};

Status characterize_multiview_object_color(
  const MultiviewObjectHypothesis & hypothesis, MultiviewObjectColor & output);

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__MULTIVIEW_OBJECT_COLOR_H_
