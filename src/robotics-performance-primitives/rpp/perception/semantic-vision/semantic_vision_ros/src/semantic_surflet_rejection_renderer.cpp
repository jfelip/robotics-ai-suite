// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_ros/semantic_surflet_rejection_renderer.h"

#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <sensor_msgs/msg/image.hpp>

namespace semantic_vision
{
namespace
{

cv::Mat mask_view(const sensor_msgs::msg::Image & image)
{
  return cv::Mat(
    static_cast<int>(image.height), static_cast<int>(image.width), CV_8UC1,
    const_cast<std::uint8_t *>(image.data.data()), static_cast<std::size_t>(image.step));
}

bool valid_mono8_patch(
  const sensor_msgs::msg::Image & image, const std::uint32_t width, const std::uint32_t height)
{
  return image.width == width && image.height == height && image.encoding == "mono8" &&
         image.step >= image.width &&
         image.step <=
           std::numeric_limits<std::size_t>::max() / static_cast<std::size_t>(image.height) &&
         image.data.size() >=
           static_cast<std::size_t>(image.step) * static_cast<std::size_t>(image.height);
}

void blend_pixel(cv::Vec3b & pixel, const cv::Vec3b & color, const float alpha)
{
  const float background_weight = 1.0F - alpha;
  for (int channel = 0; channel < 3; ++channel) {
    pixel[channel] = cv::saturate_cast<std::uint8_t>(
      background_weight * static_cast<float>(pixel[channel]) +
      alpha * static_cast<float>(color[channel]));
  }
}

}  // namespace

Status SemanticSurfletRejectionRenderOptions::validate() const
{
  if (
    !std::isfinite(support_alpha) || support_alpha < 0.0F || support_alpha > 1.0F ||
    !std::isfinite(source_support_alpha) || source_support_alpha < 0.0F ||
    source_support_alpha > 1.0F) {
    return Status::error(
      StatusCode::kInvalidArgument, "semantic surflet rejection render options are invalid");
  }
  return Status::ok();
}

Status SemanticSurfletRejectionRenderer::apply(
  const semantic_vision_msgs::msg::SemanticSurfletArray & array, const StablePalette & palette,
  const SemanticSurfletRejectionRenderOptions & options, cv::Mat & rgb_image,
  SemanticSurfletRejectionRenderStats & stats) const
{
  stats = SemanticSurfletRejectionRenderStats();
  const Status options_status = options.validate();
  if (!options_status.is_ok()) {
    return options_status;
  }
  if (
    rgb_image.empty() || rgb_image.type() != CV_8UC3 ||
    (array.camera_info.width != 0U &&
     array.camera_info.width != static_cast<std::uint32_t>(rgb_image.cols)) ||
    (array.camera_info.height != 0U &&
     array.camera_info.height != static_cast<std::uint32_t>(rgb_image.rows))) {
    return Status::error(
      StatusCode::kInvalidArgument, "semantic surflet rejection source image is invalid");
  }

  const cv::Vec3b graph_rejected(255U, 0U, 255U);
  const cv::Vec3b non_dominant(255U, 128U, 0U);
  const cv::Vec3b legacy_rejected(255U, 0U, 0U);
  const cv::Vec3b imputed(0U, 255U, 255U);
  cv::Mat selected_confidence(
    rgb_image.size(), CV_32FC1, cv::Scalar(-std::numeric_limits<float>::infinity()));
  cv::Mat selected_observation(
    rgb_image.size(), CV_32SC1, cv::Scalar(std::numeric_limits<int>::max()));
  cv::Mat selected_class(rgb_image.size(), CV_32SC1, cv::Scalar(-1));
  cv::Mat selected_state = cv::Mat::zeros(rgb_image.size(), CV_8UC1);
  cv::Mat selected_source = cv::Mat::zeros(rgb_image.size(), CV_8UC1);
  for (const semantic_vision_msgs::msg::SemanticSurflet & surflet : array.surflets) {
    if (
      surflet.roi_x < 0 || surflet.roi_y < 0 ||
      surflet.observation_id > static_cast<std::uint32_t>(std::numeric_limits<int>::max()) ||
      surflet.roi_width == 0U || surflet.roi_height == 0U ||
      surflet.roi_width > static_cast<std::uint32_t>(std::numeric_limits<int>::max()) ||
      surflet.roi_height > static_cast<std::uint32_t>(std::numeric_limits<int>::max()) ||
      surflet.roi_x > rgb_image.cols - static_cast<int>(surflet.roi_width) ||
      surflet.roi_y > rgb_image.rows - static_cast<int>(surflet.roi_height) ||
      !valid_mono8_patch(surflet.support_state_patch, surflet.roi_width, surflet.roi_height)) {
      return Status::error(
        StatusCode::kInvalidArgument, "semantic surflet rejection patch is invalid");
    }

    const cv::Mat state = mask_view(surflet.support_state_patch);
    for (int row = 0; row < state.rows; ++row) {
      const std::uint8_t * state_row = state.ptr<std::uint8_t>(row);
      for (int column = 0; column < state.cols; ++column) {
        if (
          state_row[column] ==
          semantic_vision_msgs::msg::SemanticSurflet::OUTSIDE_DETECTOR_SUPPORT) {
          continue;
        }
        const int source_row_index = surflet.roi_y + row;
        const int source_column_index = surflet.roi_x + column;
        float & confidence = selected_confidence.at<float>(source_row_index, source_column_index);
        int & observation = selected_observation.at<int>(source_row_index, source_column_index);
        const int candidate_observation = static_cast<int>(surflet.observation_id);
        if (
          surflet.confidence < confidence ||
          (surflet.confidence == confidence && candidate_observation >= observation)) {
          continue;
        }
        confidence = surflet.confidence;
        observation = candidate_observation;
        selected_class.at<int>(source_row_index, source_column_index) = surflet.class_id;
        selected_state.at<std::uint8_t>(source_row_index, source_column_index) = state_row[column];
        selected_source.at<std::uint8_t>(source_row_index, source_column_index) = 1U;
      }
    }
  }

  std::map<int, cv::Vec3b> class_colors;
  for (int row = 0; row < rgb_image.rows; ++row) {
    cv::Vec3b * pixels = rgb_image.ptr<cv::Vec3b>(row);
    for (int column = 0; column < rgb_image.cols; ++column) {
      if (selected_source.at<std::uint8_t>(row, column) == 0U) {
        continue;
      }
      ++stats.source_support_pixels;
      const std::uint8_t state = selected_state.at<std::uint8_t>(row, column);
      if (state == semantic_vision_msgs::msg::SemanticSurflet::MISSING_DEPTH_UNRESOLVED) {
        continue;
      }
      const int class_id = selected_class.at<int>(row, column);
      auto found = class_colors.find(class_id);
      if (found == class_colors.end()) {
        found = class_colors.emplace(class_id, palette.class_rgb(class_id)).first;
      }
      blend_pixel(pixels[column], found->second, options.source_support_alpha);
      if (state == semantic_vision_msgs::msg::SemanticSurflet::ACCEPTED_MEASURED_DEPTH) {
        ++stats.accepted_pixels;
        blend_pixel(pixels[column], found->second, options.support_alpha);
      } else if (
        state ==
        semantic_vision_msgs::msg::SemanticSurflet::MEASURED_DEPTH_REJECTED_GRAPH_EROSION) {
        ++stats.graph_rejected_pixels;
        blend_pixel(pixels[column], graph_rejected, options.support_alpha);
      } else if (
        state == semantic_vision_msgs::msg::SemanticSurflet::
                   MEASURED_DEPTH_REJECTED_NON_DOMINANT_COMPONENT) {
        ++stats.non_dominant_pixels;
        blend_pixel(pixels[column], non_dominant, options.support_alpha);
      } else if (
        state ==
        semantic_vision_msgs::msg::SemanticSurflet::MEASURED_DEPTH_REJECTED_COMPONENT_TOO_SMALL) {
        ++stats.component_too_small_pixels;
        blend_pixel(pixels[column], non_dominant, options.support_alpha);
      } else if (
        state ==
        semantic_vision_msgs::msg::SemanticSurflet::MEASURED_DEPTH_REJECTED_LEGACY_POLICY) {
        ++stats.legacy_rejected_pixels;
        blend_pixel(pixels[column], legacy_rejected, options.support_alpha);
      } else if (
        state == semantic_vision_msgs::msg::SemanticSurflet::MISSING_DEPTH_ESTIMATED_DIAGNOSTIC) {
        ++stats.imputed_pixels;
        blend_pixel(pixels[column], imputed, options.support_alpha);
      }
    }
  }
  return Status::ok();
}

}  // namespace semantic_vision
