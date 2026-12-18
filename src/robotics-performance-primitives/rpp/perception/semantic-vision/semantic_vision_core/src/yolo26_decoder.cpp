// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_core/yolo26_decoder.h"

#include <cmath>
#include <cstddef>

#include "yolo26_tensor_layout.h"

namespace semantic_vision
{
namespace
{

bool is_finite_row(const float * row)
{
  for (std::size_t index = 0; index < detail::kDetectionWidth; ++index) {
    if (!std::isfinite(row[index])) {
      return false;
    }
  }
  return true;
}

}  // namespace

Status Yolo26Decoder::decode(
  const RawTensor & detections, float confidence_threshold, int class_count,
  std::vector<DetectionCandidate> & output, bool skip_invalid_candidates) const
{
  output.clear();

  if (!detail::has_detection_shape(detections)) {
    return Status::error(StatusCode::kInvalidArgument, "detection tensor shape must be [1,300,38]");
  }
  if (detections.data.size() != detail::kDetectionCount * detail::kDetectionWidth) {
    return Status::error(
      StatusCode::kInvalidArgument, "detection tensor element count does not match its shape");
  }
  if (
    !std::isfinite(confidence_threshold) || confidence_threshold < 0.0F ||
    confidence_threshold > 1.0F) {
    return Status::error(
      StatusCode::kInvalidArgument, "confidence threshold must be in the range 0 to 1");
  }
  if (class_count <= 0) {
    return Status::error(StatusCode::kInvalidArgument, "class count must be positive");
  }

  for (std::size_t candidate_index = 0; candidate_index < detail::kDetectionCount;
       ++candidate_index) {
    const float * row = detections.data.data() + candidate_index * detail::kDetectionWidth;
    const float confidence = row[4];
    if (!std::isfinite(confidence)) {
      if (skip_invalid_candidates) {
        continue;
      }
      return Status::error(StatusCode::kInternalError, "detection confidence is not finite");
    }
    if (confidence < confidence_threshold) {
      continue;
    }
    if (confidence > 1.0F) {
      if (skip_invalid_candidates) {
        continue;
      }
      return Status::error(StatusCode::kInternalError, "detection confidence is greater than 1");
    }
    if (!is_finite_row(row)) {
      if (skip_invalid_candidates) {
        continue;
      }
      return Status::error(
        StatusCode::kInternalError, "accepted detection contains a non-finite value");
    }
    if (row[2] < row[0] || row[3] < row[1]) {
      if (skip_invalid_candidates) {
        continue;
      }
      return Status::error(
        StatusCode::kInternalError, "accepted detection has inverted box coordinates");
    }

    const long rounded_class = std::lround(row[5]);
    if (rounded_class < 0L || rounded_class >= class_count) {
      if (skip_invalid_candidates) {
        continue;
      }
      return Status::error(
        StatusCode::kInternalError, "accepted detection has an invalid class ID");
    }

    DetectionCandidate candidate;
    candidate.x1 = row[0];
    candidate.y1 = row[1];
    candidate.x2 = row[2];
    candidate.y2 = row[3];
    candidate.confidence = confidence;
    candidate.raw_class_id = static_cast<int>(rounded_class);
    candidate.class_id = candidate.raw_class_id;
    for (std::size_t coefficient = 0; coefficient < detail::kMaskCoefficientCount; ++coefficient) {
      candidate.mask_coefficients[coefficient] = row[6U + coefficient];
    }
    output.push_back(candidate);
  }

  return Status::ok();
}

}  // namespace semantic_vision
