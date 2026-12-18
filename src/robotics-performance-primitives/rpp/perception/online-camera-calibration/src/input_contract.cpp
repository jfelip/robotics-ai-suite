// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "online_camera_calibration/input_contract.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <sstream>
#include <utility>

namespace online_camera_calibration
{
namespace
{

std::string fingerprint(const ImageMetadata & image, const CameraInfoMetadata & info)
{
  std::ostringstream value;
  value << image.width << ':' << image.height << ':' << image.encoding << ':' << image.frame_id
        << ':' << info.width << ':' << info.height << ':' << info.distortion_model << ':'
        << info.frame_id << ':' << info.fx << ':' << info.fy << ':' << info.cx << ':' << info.cy;
  return value.str();
}

}  // namespace

CameraInputContract::CameraInputContract(CameraConfig camera, InputContractPolicy policy)
: camera_(std::move(camera)), policy_(policy)
{
}

InputCheck CameraInputContract::check(
  const ImageMetadata & image, const CameraInfoMetadata & info, std::int64_t now_ns)
{
  auto reason = check_image(image);
  if (reason == InputRejection::none) {
    reason = check_camera_info(image, info);
  }
  if (reason == InputRejection::none) {
    reason = check_timing(image, info, now_ns);
  }
  if (reason != InputRejection::none) {
    return {false, reason, stream_epoch_};
  }
  auto current = fingerprint(image, info);
  if (geometry_fingerprint_ && *geometry_fingerprint_ != current) {
    ++stream_epoch_;
  }
  geometry_fingerprint_ = std::move(current);
  previous_image_ns_ = image.timestamp_ns;
  return {true, InputRejection::none, stream_epoch_};
}

InputRejection CameraInputContract::check_image(const ImageMetadata & image) const
{
  if (image.width <= 0 || image.height <= 0) {
    return InputRejection::image_dimensions;
  }
  const auto & accepted = camera_.expected_encodings;
  if (std::find(accepted.begin(), accepted.end(), image.encoding) == accepted.end()) {
    return InputRejection::image_encoding;
  }
  if (image.frame_id != camera_.optical_frame) {
    return InputRejection::image_frame;
  }
  return InputRejection::none;
}

InputRejection CameraInputContract::check_camera_info(
  const ImageMetadata & image, const CameraInfoMetadata & info) const
{
  if (info.width != image.width || info.height != image.height) {
    return InputRejection::camera_info_dimensions;
  }
  if (info.frame_id != camera_.optical_frame) {
    return InputRejection::camera_info_frame;
  }
  const bool finite = std::isfinite(info.fx) && std::isfinite(info.fy) && std::isfinite(info.cx) &&
                      std::isfinite(info.cy);
  if (!finite || info.fx <= 0.0 || info.fy <= 0.0) {
    return InputRejection::camera_info_intrinsics;
  }
  return InputRejection::none;
}

InputRejection CameraInputContract::check_timing(
  const ImageMetadata & image, const CameraInfoMetadata & info, std::int64_t now_ns) const
{
  if (info.timestamp_ns - image.timestamp_ns > policy_.maximum_image_info_delta_ns) {
    return InputRejection::camera_info_stale;
  }
  if (now_ns - image.timestamp_ns > policy_.maximum_image_age_ns) {
    return InputRejection::image_stale;
  }
  if (previous_image_ns_ && image.timestamp_ns <= *previous_image_ns_) {
    return InputRejection::timestamp_order;
  }
  return InputRejection::none;
}

std::string to_string(InputRejection reason)
{
  static const std::array<std::pair<InputRejection, const char *>, 10> names{{
    {InputRejection::none, "none"},
    {InputRejection::image_dimensions, "image_dimensions"},
    {InputRejection::image_encoding, "image_encoding"},
    {InputRejection::image_frame, "image_frame"},
    {InputRejection::camera_info_dimensions, "camera_info_dimensions"},
    {InputRejection::camera_info_frame, "camera_info_frame"},
    {InputRejection::camera_info_intrinsics, "camera_info_intrinsics"},
    {InputRejection::camera_info_stale, "camera_info_stale"},
    {InputRejection::image_stale, "image_stale"},
    {InputRejection::timestamp_order, "timestamp_order"},
  }};
  const auto entry = std::find_if(
    names.begin(), names.end(), [reason](const auto & item) { return item.first == reason; });
  return entry == names.end() ? "unknown" : entry->second;
}

}  // namespace online_camera_calibration
