// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_core/mask_eroder.h"

#include <opencv2/imgproc.hpp>

namespace semantic_vision
{

MaskEroder::MaskEroder()
{
  for (int pixels = 1; pixels <= kMaximumMaskErosionPixels; ++pixels) {
    const int diameter = pixels * 2 + 1;
    kernels_[static_cast<std::size_t>(pixels)] =
      cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(diameter, diameter));
  }
}

Status MaskEroder::apply(int pixels, InferenceResult & result) const
{
  if (pixels < 0 || pixels > kMaximumMaskErosionPixels) {
    return Status::error(
      StatusCode::kInvalidArgument, "mask erosion pixels must be in the range 0 to 10");
  }
  for (InstanceResult & instance : result.instances) {
    if (instance.roi_mask.empty()) {
      continue;
    }
    if (instance.roi_mask.type() != CV_8UC1) {
      return Status::error(StatusCode::kInvalidArgument, "mask erosion requires CV_8UC1 ROI masks");
    }
    if (instance.pre_erosion_roi_mask.empty()) {
      instance.pre_erosion_roi_mask = instance.roi_mask;
    }
    if (
      instance.pre_erosion_roi_mask.type() != CV_8UC1 ||
      instance.pre_erosion_roi_mask.size() != instance.roi_mask.size()) {
      return Status::error(
        StatusCode::kInvalidArgument, "pre-erosion mask must match the compact ROI mask");
    }
    if (pixels == 0) {
      instance.roi_mask = instance.pre_erosion_roi_mask;
      continue;
    }
    cv::Mat eroded;
    cv::erode(
      instance.pre_erosion_roi_mask, eroded, kernels_[static_cast<std::size_t>(pixels)],
      cv::Point(-1, -1), 1, cv::BORDER_CONSTANT, cv::Scalar(0));
    instance.roi_mask = eroded;
  }
  return Status::ok();
}

}  // namespace semantic_vision
