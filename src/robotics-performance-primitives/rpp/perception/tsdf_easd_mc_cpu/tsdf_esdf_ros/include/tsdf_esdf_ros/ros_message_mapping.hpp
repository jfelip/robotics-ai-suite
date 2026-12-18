// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_ROS_ROS_MESSAGE_MAPPING_HPP
#define TSDF_ESDF_ROS_ROS_MESSAGE_MAPPING_HPP

#include <cmath>
#include <cstdint>
#include <limits>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <stdexcept>
#include <string>
#include <tsdf_esdf_msgs/msg/camera_calibration.hpp>
#include <tsdf_esdf_msgs/msg/image_payload.hpp>

namespace tsdf_esdf_ros
{

inline tsdf_esdf_msgs::msg::ImagePayload mapRosDepthImage(
  const sensor_msgs::msg::Image & image, const std::string & camera_id,
  std::uint64_t source_sequence)
{
  if (
    camera_id.empty() || source_sequence == 0u || image.header.frame_id.empty() ||
    image.encoding != "16UC1" || image.width == 0u || image.height == 0u ||
    image.step < image.width * 2u || (image.step % 2u) != 0u) {
    throw std::invalid_argument("invalid ROS depth image contract");
  }
  const std::size_t required_bytes = static_cast<std::size_t>(image.step) * image.height;
  if (image.data.size() < required_bytes || required_bytes > 268435456u) {
    throw std::invalid_argument("ROS depth image payload is invalid or too large");
  }

  tsdf_esdf_msgs::msg::ImagePayload payload;
  payload.encoding = image.encoding;
  payload.width = image.width;
  payload.height = image.height;
  payload.step = image.step;
  payload.is_bigendian = image.is_bigendian != 0u;
  payload.data.assign(image.data.begin(), image.data.end());
  payload.source_stamp = image.header.stamp;
  payload.source_sequence = source_sequence;
  payload.source_frame_id = image.header.frame_id;
  return payload;
}

inline tsdf_esdf_msgs::msg::CameraCalibration mapRosCameraInfo(
  const sensor_msgs::msg::CameraInfo & info, const std::string & camera_id,
  std::uint64_t calibration_version, const std::string & color_frame_id = "",
  bool color_registered_to_depth = false)
{
  if (
    camera_id.empty() || calibration_version == 0u || info.header.frame_id.empty() ||
    info.width == 0u || info.height == 0u || !std::isfinite(info.k[0]) ||
    !std::isfinite(info.k[4]) || !std::isfinite(info.k[2]) || !std::isfinite(info.k[5]) ||
    info.k[0] <= 0.0 || info.k[4] <= 0.0) {
    throw std::invalid_argument("invalid ROS camera calibration contract");
  }
  for (double coefficient : info.d) {
    if (!std::isfinite(coefficient)) {
      throw std::invalid_argument("camera calibration contains non-finite distortion");
    }
  }

  tsdf_esdf_msgs::msg::CameraCalibration calibration;
  calibration.camera_id = camera_id;
  calibration.depth_frame_id = info.header.frame_id;
  calibration.color_frame_id = color_frame_id;
  calibration.width = info.width;
  calibration.height = info.height;
  for (std::size_t i = 0u; i < 9u; ++i) {
    calibration.intrinsic_matrix[i] = info.k[i];
  }
  calibration.distortion_coefficients.assign(info.d.begin(), info.d.end());
  calibration.calibration_version = calibration_version;
  calibration.color_registered_to_depth = color_registered_to_depth;
  return calibration;
}

}  // namespace tsdf_esdf_ros

#endif
