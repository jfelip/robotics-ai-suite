// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__PREPROCESSOR_H_
#define SEMANTIC_VISION_CORE__PREPROCESSOR_H_

#include <opencv2/core/mat.hpp>
#include <vector>

#include "semantic_vision_core/inference_types.h"
#include "semantic_vision_core/status.h"

namespace semantic_vision
{

class Preprocessor final
{
public:
  Preprocessor(int model_width, int model_height, int pad_value);

  Status prepare(
    const cv::Mat & rgb_image, std::vector<float> & nchw_tensor, LetterboxInfo & letterbox) const;

  Status prepare_batch(
    const std::vector<cv::Mat> & rgb_images, std::vector<float> & nchw_tensor,
    std::vector<LetterboxInfo> & letterboxes) const;

private:
  Status prepare_into(
    const cv::Mat & rgb_image, float * nchw_tensor, LetterboxInfo & letterbox) const;

  int model_width_;
  int model_height_;
  int pad_value_;
  mutable cv::Mat letterboxed_;
};

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__PREPROCESSOR_H_
