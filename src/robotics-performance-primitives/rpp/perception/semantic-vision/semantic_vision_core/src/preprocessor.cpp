// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_core/preprocessor.h"

#include <algorithm>
#include <cmath>
#include <exception>
#include <opencv2/imgproc.hpp>

namespace semantic_vision
{
namespace
{

Status validate_input(
  const cv::Mat & rgb_image, const int model_width, const int model_height, const int pad_value)
{
  if (rgb_image.empty()) {
    return Status::error(StatusCode::kInvalidArgument, "input image is empty");
  }
  if (rgb_image.type() != CV_8UC3) {
    return Status::error(StatusCode::kInvalidArgument, "RGB input image must have type CV_8UC3");
  }
  if (model_width <= 0 || model_height <= 0) {
    return Status::error(StatusCode::kInvalidArgument, "model dimensions must be positive");
  }
  if (pad_value < 0 || pad_value > 255) {
    return Status::error(StatusCode::kInvalidArgument, "pad value must be in the range 0 to 255");
  }
  return Status::ok();
}

}  // namespace

Preprocessor::Preprocessor(int model_width, int model_height, int pad_value)
: model_width_(model_width), model_height_(model_height), pad_value_(pad_value)
{
}

Status Preprocessor::prepare(
  const cv::Mat & rgb_image, std::vector<float> & nchw_tensor, LetterboxInfo & letterbox) const
{
  nchw_tensor.clear();
  letterbox = LetterboxInfo();
  const Status validation = validate_input(rgb_image, model_width_, model_height_, pad_value_);
  if (!validation.is_ok()) {
    return validation;
  }
  const std::size_t image_elements =
    3U * static_cast<std::size_t>(model_width_) * static_cast<std::size_t>(model_height_);
  nchw_tensor.resize(image_elements);
  const Status status = prepare_into(rgb_image, nchw_tensor.data(), letterbox);
  if (!status.is_ok()) {
    nchw_tensor.clear();
    letterbox = LetterboxInfo();
  }
  return status;
}

Status Preprocessor::prepare_into(
  const cv::Mat & rgb_image, float * nchw_tensor, LetterboxInfo & letterbox) const
{
  try {
    const float width_scale = static_cast<float>(model_width_) / static_cast<float>(rgb_image.cols);
    const float height_scale =
      static_cast<float>(model_height_) / static_cast<float>(rgb_image.rows);
    const float scale = std::min(width_scale, height_scale);

    const int resized_width =
      std::min(model_width_, std::max(1, static_cast<int>(std::round(rgb_image.cols * scale))));
    const int resized_height =
      std::min(model_height_, std::max(1, static_cast<int>(std::round(rgb_image.rows * scale))));
    const int pad_left = (model_width_ - resized_width) / 2;
    const int pad_top = (model_height_ - resized_height) / 2;

    const int interpolation = scale < 1.0F ? cv::INTER_AREA : cv::INTER_LINEAR;
    letterboxed_.create(model_height_, model_width_, CV_8UC3);
    letterboxed_.setTo(cv::Scalar(pad_value_, pad_value_, pad_value_));
    cv::Mat resized_region =
      letterboxed_(cv::Rect(pad_left, pad_top, resized_width, resized_height));
    cv::resize(rgb_image, resized_region, resized_region.size(), 0.0, 0.0, interpolation);

    const std::size_t plane_size =
      static_cast<std::size_t>(model_width_) * static_cast<std::size_t>(model_height_);

    for (int row = 0; row < model_height_; ++row) {
      const cv::Vec3b * pixels = letterboxed_.ptr<cv::Vec3b>(row);
      for (int column = 0; column < model_width_; ++column) {
        const std::size_t index =
          static_cast<std::size_t>(row) * static_cast<std::size_t>(model_width_) +
          static_cast<std::size_t>(column);
        nchw_tensor[index] = static_cast<float>(pixels[column][0]) / 255.0F;
        nchw_tensor[plane_size + index] = static_cast<float>(pixels[column][1]) / 255.0F;
        nchw_tensor[2U * plane_size + index] = static_cast<float>(pixels[column][2]) / 255.0F;
      }
    }

    letterbox.source_width = rgb_image.cols;
    letterbox.source_height = rgb_image.rows;
    letterbox.model_width = model_width_;
    letterbox.model_height = model_height_;
    letterbox.resized_width = resized_width;
    letterbox.resized_height = resized_height;
    letterbox.pad_left = pad_left;
    letterbox.pad_top = pad_top;
    letterbox.scale = scale;
  } catch (const std::exception & error) {
    return Status::error(StatusCode::kInternalError, error.what());
  }

  return Status::ok();
}

Status Preprocessor::prepare_batch(
  const std::vector<cv::Mat> & rgb_images, std::vector<float> & nchw_tensor,
  std::vector<LetterboxInfo> & letterboxes) const
{
  nchw_tensor.clear();
  letterboxes.clear();
  if (rgb_images.empty() || rgb_images.size() > 4U) {
    return Status::error(
      StatusCode::kInvalidArgument, "RGB batch must contain between 1 and 4 images");
  }
  for (const cv::Mat & image : rgb_images) {
    const Status validation = validate_input(image, model_width_, model_height_, pad_value_);
    if (!validation.is_ok()) {
      return validation;
    }
  }

  const std::size_t image_elements =
    3U * static_cast<std::size_t>(model_width_) * static_cast<std::size_t>(model_height_);
  nchw_tensor.resize(rgb_images.size() * image_elements);
  letterboxes.resize(rgb_images.size());
  for (std::size_t index = 0U; index < rgb_images.size(); ++index) {
    const Status status = prepare_into(
      rgb_images[index], nchw_tensor.data() + index * image_elements, letterboxes[index]);
    if (!status.is_ok()) {
      nchw_tensor.clear();
      letterboxes.clear();
      return status;
    }
  }
  return Status::ok();
}

}  // namespace semantic_vision
