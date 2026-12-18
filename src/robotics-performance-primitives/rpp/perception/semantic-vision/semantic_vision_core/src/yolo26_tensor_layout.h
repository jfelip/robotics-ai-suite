// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__YOLO26_TENSOR_LAYOUT_H_
#define SEMANTIC_VISION_CORE__YOLO26_TENSOR_LAYOUT_H_

#include <cstddef>
#include <vector>

#include "semantic_vision_core/inference_types.h"

namespace semantic_vision
{
namespace detail
{

constexpr std::size_t kDetectionCount = 300U;
constexpr std::size_t kDetectionWidth = 38U;
constexpr std::size_t kMaskCoefficientCount = 32U;

inline bool has_detection_shape(const RawTensor & tensor, std::size_t batch = 1U)
{
  return tensor.shape == std::vector<std::size_t>({batch, kDetectionCount, kDetectionWidth});
}

inline bool has_prototype_shape(
  const RawTensor & tensor, int model_width, int model_height, std::size_t batch = 1U)
{
  return tensor.shape ==
         std::vector<std::size_t>(
           {batch, kMaskCoefficientCount, static_cast<std::size_t>(model_height / 4),
            static_cast<std::size_t>(model_width / 4)});
}

}  // namespace detail
}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__YOLO26_TENSOR_LAYOUT_H_
