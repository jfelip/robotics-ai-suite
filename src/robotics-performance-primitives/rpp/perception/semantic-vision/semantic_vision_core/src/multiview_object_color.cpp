// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_core/multiview_object_color.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace semantic_vision
{
namespace
{

unsigned char median(std::vector<unsigned char> values)
{
  const std::size_t middle = values.size() / 2U;
  std::nth_element(values.begin(), values.begin() + middle, values.end());
  return values[middle];
}

std::string color_name(const cv::Vec3b & rgb)
{
  const double red = static_cast<double>(rgb[0]) / 255.0;
  const double green = static_cast<double>(rgb[1]) / 255.0;
  const double blue = static_cast<double>(rgb[2]) / 255.0;
  const double maximum = std::max(red, std::max(green, blue));
  const double minimum = std::min(red, std::min(green, blue));
  const double range = maximum - minimum;
  const double saturation = maximum <= 0.0 ? 0.0 : range / maximum;
  if (maximum < 0.18) {
    return "black";
  }
  if (saturation < 0.12) {
    return maximum > 0.82 ? "white" : "gray";
  }

  double hue_degrees = 0.0;
  if (range > 0.0 && maximum == red) {
    hue_degrees = 60.0 * std::fmod((green - blue) / range, 6.0);
  } else if (range > 0.0 && maximum == green) {
    hue_degrees = 60.0 * (((blue - red) / range) + 2.0);
  } else if (range > 0.0) {
    hue_degrees = 60.0 * (((red - green) / range) + 4.0);
  }
  if (hue_degrees < 0.0) {
    hue_degrees += 360.0;
  }
  if (hue_degrees >= 15.0 && hue_degrees < 45.0 && maximum < 0.55) {
    return "brown";
  }
  if (hue_degrees < 15.0 || hue_degrees >= 345.0) {
    return "red";
  }
  if (hue_degrees < 45.0) {
    return "orange";
  }
  if (hue_degrees < 70.0) {
    return "yellow";
  }
  if (hue_degrees < 165.0) {
    return "green";
  }
  if (hue_degrees < 255.0) {
    return "blue";
  }
  if (hue_degrees < 290.0) {
    return "purple";
  }
  return "pink";
}

}  // namespace

Status characterize_multiview_object_color(
  const MultiviewObjectHypothesis & hypothesis, MultiviewObjectColor & output)
{
  output = MultiviewObjectColor();
  if (hypothesis.pooled_points.empty()) {
    return Status::ok();
  }
  std::vector<unsigned char> red;
  std::vector<unsigned char> green;
  std::vector<unsigned char> blue;
  red.reserve(hypothesis.pooled_points.size());
  green.reserve(hypothesis.pooled_points.size());
  blue.reserve(hypothesis.pooled_points.size());
  for (const MultiviewHypothesisPoint & point : hypothesis.pooled_points) {
    red.push_back(point.sample.rgb[0]);
    green.push_back(point.sample.rgb[1]);
    blue.push_back(point.sample.rgb[2]);
  }
  output.rgb = cv::Vec3b(median(red), median(green), median(blue));
  output.name = color_name(output.rgb);
  output.sample_count = static_cast<std::uint32_t>(hypothesis.pooled_points.size());
  output.confidence = 1.0F;
  return Status::ok();
}

}  // namespace semantic_vision
