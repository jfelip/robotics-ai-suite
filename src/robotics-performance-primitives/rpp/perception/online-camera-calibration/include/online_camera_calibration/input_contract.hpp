// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include "online_camera_calibration/configuration.hpp"

namespace online_camera_calibration
{

struct ImageMetadata
{
  int width{0};
  int height{0};
  std::string encoding;
  std::string frame_id;
  std::int64_t timestamp_ns{0};
};

struct CameraInfoMetadata
{
  int width{0};
  int height{0};
  std::string distortion_model;
  std::string frame_id;
  std::int64_t timestamp_ns{0};
  double fx{0.0};
  double fy{0.0};
  double cx{0.0};
  double cy{0.0};
};

struct InputContractPolicy
{
  /// Largest allowed lead of the CameraInfo stamp over the image stamp.
  std::int64_t maximum_image_info_delta_ns{100'000'000};
  /// Largest allowed age of an image when it is processed.
  std::int64_t maximum_image_age_ns{500'000'000};
};

enum class InputRejection
{
  none,
  image_dimensions,
  image_encoding,
  image_frame,
  camera_info_dimensions,
  camera_info_frame,
  camera_info_intrinsics,
  camera_info_stale,
  image_stale,
  timestamp_order,
};

struct InputCheck
{
  bool accepted{false};
  InputRejection reason{InputRejection::none};
  /// Increments whenever the image or CameraInfo geometry changes.
  std::uint64_t stream_epoch{0};
};

/// Checks that an image and its CameraInfo describe one consistent stream of a camera.
class CameraInputContract
{
public:
  explicit CameraInputContract(CameraConfig camera, InputContractPolicy policy = {});

  InputCheck check(
    const ImageMetadata & image, const CameraInfoMetadata & info, std::int64_t now_ns);
  std::uint64_t stream_epoch() const { return stream_epoch_; }

private:
  InputRejection check_image(const ImageMetadata & image) const;
  InputRejection check_camera_info(
    const ImageMetadata & image, const CameraInfoMetadata & info) const;
  InputRejection check_timing(
    const ImageMetadata & image, const CameraInfoMetadata & info, std::int64_t now_ns) const;

  CameraConfig camera_;
  InputContractPolicy policy_;
  std::optional<std::int64_t> previous_image_ns_;
  std::optional<std::string> geometry_fingerprint_;
  std::uint64_t stream_epoch_{0};
};

std::string to_string(InputRejection reason);

}  // namespace online_camera_calibration
