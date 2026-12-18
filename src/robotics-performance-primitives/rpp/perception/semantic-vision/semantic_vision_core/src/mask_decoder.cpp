// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_core/mask_decoder.h"

#include <cmath>
#include <cstddef>

#include "yolo26_tensor_layout.h"

namespace semantic_vision
{
namespace
{

float sigmoid(float value)
{
  if (value >= 0.0F) {
    return 1.0F / (1.0F + std::exp(-value));
  }
  const float exponential = std::exp(value);
  return exponential / (1.0F + exponential);
}

}  // namespace

MaskDecoder::MaskDecoder(int model_width, int model_height)
: model_width_(model_width), model_height_(model_height)
{
}

Status MaskDecoder::decode(
  const DetectionCandidate & candidate, const RawTensor & prototypes,
  ProbabilityMask & output) const
{
  output = ProbabilityMask();

  if (model_width_ <= 0 || model_height_ <= 0 || model_width_ % 4 != 0 || model_height_ % 4 != 0) {
    return Status::error(
      StatusCode::kInvalidArgument, "model dimensions must be positive and divisible by four");
  }

  const int prototype_width = model_width_ / 4;
  const int prototype_height = model_height_ / 4;
  if (!detail::has_prototype_shape(prototypes, model_width_, model_height_)) {
    return Status::error(
      StatusCode::kInvalidArgument, "prototype tensor shape does not match [1,32,H/4,W/4]");
  }

  const std::size_t plane_size =
    static_cast<std::size_t>(prototype_width) * static_cast<std::size_t>(prototype_height);
  if (prototypes.data.size() != detail::kMaskCoefficientCount * plane_size) {
    return Status::error(
      StatusCode::kInvalidArgument, "prototype tensor element count does not match its shape");
  }
  if (
    !std::isfinite(candidate.x1) || !std::isfinite(candidate.y1) || !std::isfinite(candidate.x2) ||
    !std::isfinite(candidate.y2) || candidate.x2 < candidate.x1 || candidate.y2 < candidate.y1) {
    return Status::error(StatusCode::kInvalidArgument, "candidate box is invalid");
  }
  for (float coefficient : candidate.mask_coefficients) {
    if (!std::isfinite(coefficient)) {
      return Status::error(StatusCode::kInvalidArgument, "mask coefficient is not finite");
    }
  }

  output.width = prototype_width;
  output.height = prototype_height;
  output.model_width = model_width_;
  output.model_height = model_height_;
  output.data.assign(plane_size, 0.0F);

  for (int row = 0; row < prototype_height; ++row) {
    for (int column = 0; column < prototype_width; ++column) {
      const std::size_t pixel =
        static_cast<std::size_t>(row) * static_cast<std::size_t>(prototype_width) +
        static_cast<std::size_t>(column);
      float logit = 0.0F;
      for (std::size_t channel = 0; channel < detail::kMaskCoefficientCount; ++channel) {
        const float prototype = prototypes.data[channel * plane_size + pixel];
        if (!std::isfinite(prototype)) {
          output = ProbabilityMask();
          return Status::error(
            StatusCode::kInternalError, "prototype tensor contains a non-finite value");
        }
        logit += candidate.mask_coefficients[channel] * prototype;
      }
      output.data[pixel] = sigmoid(logit);
    }
  }

  return Status::ok();
}

}  // namespace semantic_vision
