// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__MASK_TYPES_H_
#define SEMANTIC_VISION_CORE__MASK_TYPES_H_

#include <opencv2/core/mat.hpp>
#include <vector>

namespace semantic_vision
{

struct ProbabilityMask
{
  int width = 0;
  int height = 0;
  int model_width = 0;
  int model_height = 0;
  std::vector<float> data;
};

struct RoiMask
{
  int x = 0;
  int y = 0;
  cv::Mat mask;
};

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__MASK_TYPES_H_
