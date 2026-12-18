// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__MASK_ERODER_H_
#define SEMANTIC_VISION_CORE__MASK_ERODER_H_

#include <array>
#include <cstddef>
#include <opencv2/core/mat.hpp>

#include "semantic_vision_core/inference_types.h"
#include "semantic_vision_core/status.h"

namespace semantic_vision
{

constexpr int kMaximumMaskErosionPixels = 10;

class MaskEroder
{
public:
  MaskEroder();

  Status apply(int pixels, InferenceResult & result) const;

private:
  std::array<cv::Mat, static_cast<std::size_t>(kMaximumMaskErosionPixels + 1)> kernels_;
};

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__MASK_ERODER_H_
