// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_ROS_INPUT_MAPPING_HPP
#define TSDF_ESDF_ROS_INPUT_MAPPING_HPP

#include <builtin_interfaces/msg/time.hpp>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <tsdf_esdf/geometry/transform.hpp>
#include <tsdf_esdf/input/camera_model.hpp>
#include <tsdf_esdf/input/depth_image.hpp>
#include <tsdf_esdf/input/depth_image_view.hpp>
#include <tsdf_esdf_msgs/msg/camera_calibration.hpp>
#include <tsdf_esdf_msgs/msg/image_payload.hpp>
#include <vector>

namespace tsdf_esdf_ros
{

inline std::uint64_t timeToNanoseconds(const builtin_interfaces::msg::Time & stamp)
{
  if (stamp.sec < 0) {
    throw std::invalid_argument("negative ROS timestamp");
  }
  const std::uint64_t seconds = static_cast<std::uint64_t>(stamp.sec);
  if (seconds > (std::numeric_limits<std::uint64_t>::max() - stamp.nanosec) / 1000000000ull) {
    throw std::invalid_argument("ROS timestamp overflows nanoseconds");
  }
  return seconds * 1000000000ull + static_cast<std::uint64_t>(stamp.nanosec);
}

struct TransformSample
{
  std::string parent_frame_id;
  std::string child_frame_id;
  builtin_interfaces::msg::Time stamp;
  std::uint64_t sequence = 0u;
  tsdf_esdf::Transform transform = tsdf_esdf::Transform::identity();
};

inline void validateTransformSample(
  const TransformSample & sample, const std::string & expected_parent,
  const std::string & expected_child, const builtin_interfaces::msg::Time & query,
  std::uint64_t max_age_nanoseconds)
{
  const std::uint64_t sample_ns = timeToNanoseconds(sample.stamp);
  const std::uint64_t query_ns = timeToNanoseconds(query);
  if (
    sample.parent_frame_id != expected_parent || sample.child_frame_id != expected_child ||
    sample.sequence == 0u || sample.parent_frame_id.empty() || sample.child_frame_id.empty() ||
    sample_ns > query_ns || query_ns - sample_ns > max_age_nanoseconds) {
    throw std::invalid_argument("TF sample has wrong direction or is stale");
  }
}

inline std::uint64_t validateCaptureGroup(
  const std::vector<tsdf_esdf_msgs::msg::ImagePayload> & images,
  const std::vector<std::string> & expected_camera_ids, std::uint64_t max_skew_nanoseconds)
{
  if (images.empty() || images.size() != expected_camera_ids.size()) {
    throw std::invalid_argument("capture group has the wrong camera count");
  }
  std::uint64_t minimum_stamp = timeToNanoseconds(images.front().source_stamp);
  std::uint64_t maximum_stamp = minimum_stamp;
  const std::uint64_t sequence = images.front().source_sequence;
  if (sequence == 0u || images.front().source_frame_id.empty()) {
    throw std::invalid_argument("capture group has incomplete source identity");
  }
  for (std::size_t index = 0u; index < images.size(); ++index) {
    const std::uint64_t stamp = timeToNanoseconds(images[index].source_stamp);
    // The configured camera ID identifies the ordered stream. The source frame
    // is an independent TF identity (for example,
    // front_yn_depth_optical_frame) and must be preserved for TF lookup.
    if (images[index].source_frame_id.empty() || images[index].source_sequence != sequence) {
      throw std::invalid_argument("capture group identity or skew mismatch");
    }
    if (stamp < minimum_stamp) {
      minimum_stamp = stamp;
    }
    if (stamp > maximum_stamp) {
      maximum_stamp = stamp;
    }
  }
  if (maximum_stamp - minimum_stamp > max_skew_nanoseconds) {
    throw std::invalid_argument("capture group identity or skew mismatch");
  }
  return sequence;
}

inline std::uint64_t validateCaptureGroupView(
  const std::vector<const tsdf_esdf_msgs::msg::ImagePayload *> & images,
  const std::vector<std::string> & expected_camera_ids, std::uint64_t max_skew_nanoseconds)
{
  if (images.empty() || images.size() != expected_camera_ids.size()) {
    throw std::invalid_argument("capture group has the wrong camera count");
  }
  const auto * first = images.front();
  if (first == nullptr) {
    throw std::invalid_argument("capture group contains a null image");
  }
  std::uint64_t minimum_stamp = timeToNanoseconds(first->source_stamp);
  std::uint64_t maximum_stamp = minimum_stamp;
  const std::uint64_t sequence = first->source_sequence;
  if (sequence == 0u || first->source_frame_id.empty()) {
    throw std::invalid_argument("capture group has incomplete source identity");
  }
  for (const auto * image : images) {
    if (image == nullptr || image->source_frame_id.empty() || image->source_sequence != sequence) {
      throw std::invalid_argument("capture group identity or skew mismatch");
    }
    const std::uint64_t stamp = timeToNanoseconds(image->source_stamp);
    minimum_stamp = std::min(minimum_stamp, stamp);
    maximum_stamp = std::max(maximum_stamp, stamp);
  }
  if (maximum_stamp - minimum_stamp > max_skew_nanoseconds) {
    throw std::invalid_argument("capture group identity or skew mismatch");
  }
  return sequence;
}

inline std::uint16_t readDepthU16(const std::uint8_t * bytes, bool bigendian)
{
  if (bigendian) {
    return static_cast<std::uint16_t>((static_cast<std::uint16_t>(bytes[0]) << 8u) | bytes[1]);
  }
  return static_cast<std::uint16_t>((static_cast<std::uint16_t>(bytes[1]) << 8u) | bytes[0]);
}

inline tsdf_esdf::DepthImage mapDepthImage(
  const tsdf_esdf_msgs::msg::ImagePayload & image, float depth_scale_m,
  std::uint16_t invalid_value = 0u)
{
  if (
    image.encoding != "16UC1" || image.width == 0u || image.height == 0u ||
    image.width > static_cast<std::uint32_t>(std::numeric_limits<int>::max()) ||
    image.height > static_cast<std::uint32_t>(std::numeric_limits<int>::max()) ||
    image.step < image.width * 2u || (image.step % 2u) != 0u || !std::isfinite(depth_scale_m) ||
    depth_scale_m <= 0.0f || image.source_frame_id.empty() || image.source_sequence == 0u) {
    throw std::invalid_argument("invalid 16UC1 depth image metadata");
  }
  const std::size_t required_bytes = static_cast<std::size_t>(image.step) * image.height;
  if (image.data.size() < required_bytes) {
    throw std::invalid_argument("depth image data is shorter than its stride");
  }
  const std::size_t row_stride_pixels = image.step / 2u;
  tsdf_esdf::DepthImage depth(
    static_cast<int>(image.width), static_cast<int>(image.height), depth_scale_m, row_stride_pixels,
    invalid_value);
  for (std::uint32_t v = 0u; v < image.height; ++v) {
    const std::uint8_t * row = &image.data[0] + static_cast<std::size_t>(v) * image.step;
    for (std::uint32_t u = 0u; u < image.width; ++u) {
      depth.set(
        static_cast<int>(u), static_cast<int>(v),
        readDepthU16(row + static_cast<std::size_t>(u) * 2u, image.is_bigendian));
    }
  }
  depth.setFrameId(image.source_frame_id);
  depth.setSequence(image.source_sequence);
  depth.setTimestampNanoseconds(timeToNanoseconds(image.source_stamp));
  return depth;
}

inline tsdf_esdf::ConstDepthImageView mapDepthImageView(
  const tsdf_esdf_msgs::msg::ImagePayload & image, float depth_scale_m,
  std::uint16_t invalid_value = 0u)
{
  if (
    image.encoding != "16UC1" || image.width == 0u || image.height == 0u ||
    image.width > static_cast<std::uint32_t>(std::numeric_limits<int>::max()) ||
    image.height > static_cast<std::uint32_t>(std::numeric_limits<int>::max()) ||
    image.step < image.width * 2u || (image.step % 2u) != 0u || !std::isfinite(depth_scale_m) ||
    depth_scale_m <= 0.0f || image.source_frame_id.empty() || image.source_sequence == 0u) {
    throw std::invalid_argument("invalid 16UC1 depth image metadata");
  }
  const std::size_t required_bytes = static_cast<std::size_t>(image.step) * image.height;
  if (image.data.size() < required_bytes) {
    throw std::invalid_argument("depth image data is shorter than its stride");
  }
  return tsdf_esdf::ConstDepthImageView(
    image.data.empty() ? static_cast<const std::uint8_t *>(0) : &image.data[0],
    static_cast<int>(image.width), static_cast<int>(image.height), image.step, depth_scale_m,
    invalid_value, image.is_bigendian);
}

inline tsdf_esdf::CameraModel mapCameraCalibration(
  const tsdf_esdf_msgs::msg::CameraCalibration & calibration,
  const tsdf_esdf::Transform & optical_to_base)
{
  if (
    calibration.camera_id.empty() || calibration.depth_frame_id.empty() ||
    calibration.width == 0u || calibration.height == 0u ||
    calibration.width > static_cast<std::uint32_t>(std::numeric_limits<int>::max()) ||
    calibration.height > static_cast<std::uint32_t>(std::numeric_limits<int>::max()) ||
    calibration.calibration_version == 0u || !std::isfinite(calibration.intrinsic_matrix[0]) ||
    !std::isfinite(calibration.intrinsic_matrix[4]) ||
    !std::isfinite(calibration.intrinsic_matrix[2]) ||
    !std::isfinite(calibration.intrinsic_matrix[5]) || calibration.intrinsic_matrix[0] <= 0.0 ||
    calibration.intrinsic_matrix[4] <= 0.0) {
    throw std::invalid_argument("invalid camera calibration");
  }
  for (double coefficient : calibration.distortion_coefficients) {
    if (!std::isfinite(coefficient) || std::fabs(coefficient) > 1e-12) {
      throw std::invalid_argument("distorted calibration is unsupported by the core");
    }
  }
  tsdf_esdf::CameraModel camera(
    static_cast<int>(calibration.width), static_cast<int>(calibration.height),
    static_cast<float>(calibration.intrinsic_matrix[0]),
    static_cast<float>(calibration.intrinsic_matrix[4]),
    static_cast<float>(calibration.intrinsic_matrix[2]),
    static_cast<float>(calibration.intrinsic_matrix[5]), optical_to_base);
  camera.setOpticalFrameId(calibration.depth_frame_id);
  camera.setBaseFrameId(
    calibration.color_frame_id.empty() ? calibration.depth_frame_id : calibration.color_frame_id);
  return camera;
}

}  // namespace tsdf_esdf_ros

#endif
