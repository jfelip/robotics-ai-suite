// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_core/source_pixel_roi.h"

#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>

namespace semantic_vision
{

Status make_source_pixel_roi(
  const SourceBox & source_box, int source_width, int source_height, SourcePixelRoi & output)
{
  output = SourcePixelRoi();
  if (source_width <= 0 || source_height <= 0) {
    return Status::error(StatusCode::kInvalidArgument, "source image dimensions must be positive");
  }
  if (
    !std::isfinite(source_box.x1) || !std::isfinite(source_box.y1) ||
    !std::isfinite(source_box.x2) || !std::isfinite(source_box.y2) ||
    source_box.x2 <= source_box.x1 || source_box.y2 <= source_box.y1) {
    return Status::error(StatusCode::kInvalidArgument, "source box is invalid");
  }

  const int x1 = std::max(0, std::min(source_width, static_cast<int>(std::floor(source_box.x1))));
  const int y1 = std::max(0, std::min(source_height, static_cast<int>(std::floor(source_box.y1))));
  const int x2 = std::max(0, std::min(source_width, static_cast<int>(std::ceil(source_box.x2))));
  const int y2 = std::max(0, std::min(source_height, static_cast<int>(std::ceil(source_box.y2))));
  if (x2 <= x1 || y2 <= y1) {
    return Status::error(StatusCode::kNotFound, "source box does not contain any source pixels");
  }

  output.x = x1;
  output.y = y1;
  output.width = x2 - x1;
  output.height = y2 - y1;
  return Status::ok();
}

Status expand_compact_source_mask(
  const cv::Mat & compact_source_mask, const SourcePixelRoi & roi, const int source_width,
  const int source_height, cv::Mat & output)
{
  output.release();
  if (
    compact_source_mask.empty() || compact_source_mask.type() != CV_8UC1 || source_width <= 0 ||
    source_height <= 0 || roi.x < 0 || roi.y < 0 || roi.width <= 0 || roi.height <= 0 ||
    roi.width > source_width || roi.height > source_height || roi.x > source_width - roi.width ||
    roi.y > source_height - roi.height || compact_source_mask.cols != roi.width ||
    compact_source_mask.rows != roi.height) {
    return Status::error(StatusCode::kInvalidArgument, "compact source mask placement is invalid");
  }

  output = cv::Mat::zeros(source_height, source_width, CV_8UC1);
  compact_source_mask.copyTo(output(cv::Rect(roi.x, roi.y, roi.width, roi.height)));
  return Status::ok();
}

Status measure_source_mask_containment(
  const cv::Mat & compact_source_mask, const SourcePixelRoi & roi, const int source_width,
  const int source_height, const int border_margin_pixels, SourceMaskContainment & output)
{
  output = SourceMaskContainment();
  if (
    compact_source_mask.empty() || compact_source_mask.type() != CV_8UC1 || source_width <= 0 ||
    source_height <= 0 || border_margin_pixels < 0 || roi.x < 0 || roi.y < 0 || roi.width <= 0 ||
    roi.height <= 0 || roi.width > source_width || roi.height > source_height ||
    roi.x > source_width - roi.width || roi.y > source_height - roi.height ||
    compact_source_mask.cols != roi.width || compact_source_mask.rows != roi.height) {
    return Status::error(StatusCode::kInvalidArgument, "source mask containment input is invalid");
  }

  const cv::Rect local_bounds = cv::boundingRect(compact_source_mask);
  if (local_bounds.empty()) {
    return Status::error(StatusCode::kNotFound, "source mask does not contain foreground pixels");
  }
  const int minimum_x = roi.x + local_bounds.x;
  const int minimum_y = roi.y + local_bounds.y;
  const int maximum_x = minimum_x + local_bounds.width - 1;
  const int maximum_y = minimum_y + local_bounds.height - 1;
  output.minimum_border_distance_pixels = std::min(
    std::min(minimum_x, minimum_y),
    std::min(source_width - 1 - maximum_x, source_height - 1 - maximum_y));
  if (output.minimum_border_distance_pixels == 0) {
    output.containment = SourceImageContainment::kClipped;
  } else if (output.minimum_border_distance_pixels <= border_margin_pixels) {
    output.containment = SourceImageContainment::kNearBorder;
  } else {
    output.containment = SourceImageContainment::kFullyContained;
  }
  return Status::ok();
}

Status classify_source_mask_containment(
  const cv::Mat & compact_source_mask, const SourcePixelRoi & roi, const int source_width,
  const int source_height, const int border_margin_pixels, SourceImageContainment & output)
{
  SourceMaskContainment measured;
  const Status status = measure_source_mask_containment(
    compact_source_mask, roi, source_width, source_height, border_margin_pixels, measured);
  output = measured.containment;
  if (!status.is_ok()) {
    output = SourceImageContainment::kUnknown;
  }
  return status;
}

}  // namespace semantic_vision
