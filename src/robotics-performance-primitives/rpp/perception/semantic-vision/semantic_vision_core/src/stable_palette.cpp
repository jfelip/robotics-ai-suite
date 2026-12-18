// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_core/stable_palette.h"

#include <algorithm>
#include <opencv2/core/mat.hpp>
#include <opencv2/imgproc.hpp>

namespace semantic_vision
{

cv::Vec3b StablePalette::class_rgb(int class_id) const
{
  const int safe_id = std::max(class_id, 0);
  const int hue = (safe_id * 47 + 11) % 180;
  return hsv_to_rgb(hue, 125, 205);
}

cv::Vec3b StablePalette::instance_rgb(int class_id, int instance_index) const
{
  const int safe_class = std::max(class_id, 0);
  const int safe_instance = std::max(instance_index, 0);
  const int hue = (safe_class * 47 + safe_instance * 29 + 11) % 180;
  const int saturation = 180 + (safe_instance % 3) * 30;
  const int value = 235 + (safe_instance % 2) * 20;
  return hsv_to_rgb(hue, saturation, value);
}

cv::Vec3b StablePalette::track_rgb(int track_id) const
{
  const int safe_track = std::max(track_id, 0);
  const int hue = (safe_track * 29 + 11) % 180;
  const int saturation = 180 + (safe_track % 3) * 30;
  const int value = 235 + (safe_track % 2) * 20;
  return hsv_to_rgb(hue, saturation, value);
}

cv::Vec3b StablePalette::hsv_to_rgb(int hue, int saturation, int value) const
{
  cv::Mat hsv(1, 1, CV_8UC3);
  hsv.at<cv::Vec3b>(0, 0) = cv::Vec3b(
    static_cast<unsigned char>(hue), static_cast<unsigned char>(saturation),
    static_cast<unsigned char>(value));
  cv::Mat rgb;
  cv::cvtColor(hsv, rgb, cv::COLOR_HSV2RGB);
  return rgb.at<cv::Vec3b>(0, 0);
}

}  // namespace semantic_vision
