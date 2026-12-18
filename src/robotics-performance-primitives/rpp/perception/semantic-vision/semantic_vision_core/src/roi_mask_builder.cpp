// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_core/roi_mask_builder.h"

#include <cmath>
#include <exception>
#include <opencv2/imgproc.hpp>

#include "semantic_vision_core/source_pixel_roi.h"

namespace semantic_vision
{

Status RoiMaskBuilder::build(
  const ProbabilityMask & probability, const LetterboxInfo & letterbox,
  const SourceBox & source_box, float threshold, RoiMask & output) const
{
  output = RoiMask();

  if (
    probability.width <= 0 || probability.height <= 0 ||
    probability.model_width != letterbox.model_width ||
    probability.model_height != letterbox.model_height) {
    return Status::error(StatusCode::kInvalidArgument, "probability mask dimensions are invalid");
  }
  const std::size_t expected_size =
    static_cast<std::size_t>(probability.width) * static_cast<std::size_t>(probability.height);
  if (probability.data.size() != expected_size) {
    return Status::error(StatusCode::kInvalidArgument, "probability mask element count is invalid");
  }
  if (
    letterbox.source_width <= 0 || letterbox.source_height <= 0 || letterbox.resized_width <= 0 ||
    letterbox.resized_height <= 0 || letterbox.pad_left < 0 || letterbox.pad_top < 0 ||
    letterbox.pad_left + letterbox.resized_width > letterbox.model_width ||
    letterbox.pad_top + letterbox.resized_height > letterbox.model_height) {
    return Status::error(StatusCode::kInvalidArgument, "letterbox metadata is invalid");
  }
  if (!std::isfinite(threshold) || threshold <= 0.0F || threshold > 1.0F) {
    return Status::error(
      StatusCode::kInvalidArgument, "mask threshold must be greater than 0 and at most 1");
  }
  SourcePixelRoi source_roi;
  const Status roi_status =
    make_source_pixel_roi(source_box, letterbox.source_width, letterbox.source_height, source_roi);
  if (!roi_status.is_ok()) {
    return roi_status;
  }

  try {
    const cv::Mat prototype(
      probability.height, probability.width, CV_32FC1,
      const_cast<float *>(probability.data.data()));
    cv::Mat model_probability;
    cv::resize(
      prototype, model_probability, cv::Size(letterbox.model_width, letterbox.model_height), 0.0,
      0.0, cv::INTER_LINEAR);

    const cv::Rect content_rect(
      letterbox.pad_left, letterbox.pad_top, letterbox.resized_width, letterbox.resized_height);
    cv::Mat source_probability;
    cv::resize(
      model_probability(content_rect), source_probability,
      cv::Size(letterbox.source_width, letterbox.source_height), 0.0, 0.0, cv::INTER_LINEAR);

    output.x = source_roi.x;
    output.y = source_roi.y;
    const cv::Rect roi_rect(source_roi.x, source_roi.y, source_roi.width, source_roi.height);
    cv::compare(source_probability(roi_rect), threshold, output.mask, cv::CMP_GE);
  } catch (const std::exception & error) {
    output = RoiMask();
    return Status::error(StatusCode::kInternalError, error.what());
  }

  return Status::ok();
}

}  // namespace semantic_vision
