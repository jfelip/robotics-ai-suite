// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_core/coordinate_mapper.h"

#include <algorithm>
#include <cmath>

namespace semantic_vision
{
namespace
{

float clip(float value, float minimum, float maximum)
{
  return std::max(minimum, std::min(value, maximum));
}

}  // namespace

Status CoordinateMapper::model_box_to_source(
  const DetectionCandidate & candidate, const LetterboxInfo & letterbox, SourceBox & output) const
{
  output = SourceBox();

  if (
    letterbox.source_width <= 0 || letterbox.source_height <= 0 || letterbox.model_width <= 0 ||
    letterbox.model_height <= 0 || letterbox.resized_width <= 0 || letterbox.resized_height <= 0 ||
    letterbox.pad_left < 0 || letterbox.pad_top < 0 ||
    letterbox.pad_left + letterbox.resized_width > letterbox.model_width ||
    letterbox.pad_top + letterbox.resized_height > letterbox.model_height ||
    !std::isfinite(letterbox.scale) || letterbox.scale <= 0.0F) {
    return Status::error(StatusCode::kInvalidArgument, "letterbox metadata is invalid");
  }
  if (
    !std::isfinite(candidate.x1) || !std::isfinite(candidate.y1) || !std::isfinite(candidate.x2) ||
    !std::isfinite(candidate.y2) || candidate.x2 < candidate.x1 || candidate.y2 < candidate.y1) {
    return Status::error(StatusCode::kInvalidArgument, "candidate box is invalid");
  }

  const float source_width = static_cast<float>(letterbox.source_width);
  const float source_height = static_cast<float>(letterbox.source_height);
  const float scale_x = static_cast<float>(letterbox.resized_width) / source_width;
  const float scale_y = static_cast<float>(letterbox.resized_height) / source_height;
  output.x1 =
    clip((candidate.x1 - static_cast<float>(letterbox.pad_left)) / scale_x, 0.0F, source_width);
  output.y1 =
    clip((candidate.y1 - static_cast<float>(letterbox.pad_top)) / scale_y, 0.0F, source_height);
  output.x2 =
    clip((candidate.x2 - static_cast<float>(letterbox.pad_left)) / scale_x, 0.0F, source_width);
  output.y2 =
    clip((candidate.y2 - static_cast<float>(letterbox.pad_top)) / scale_y, 0.0F, source_height);

  if (output.x2 <= output.x1 || output.y2 <= output.y1) {
    output = SourceBox();
    return Status::error(StatusCode::kNotFound, "candidate box does not overlap the source image");
  }

  return Status::ok();
}

}  // namespace semantic_vision
