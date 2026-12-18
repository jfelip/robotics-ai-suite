// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstddef>
#include <cstdint>
#include <opencv2/core.hpp>
#include <optional>
#include <string>
#include <vector>

#include "online_camera_calibration/apriltag_detector.hpp"
#include "online_camera_calibration/pose_fusion.hpp"

namespace online_camera_calibration
{

struct OverlayFusionRow
{
  std::int64_t tag_id{0};
  std::size_t sample_count{0};
  std::optional<FusedPose> fused;
  bool stable{false};
};

/// Text shown on the debug overlay.
struct OverlayStatus
{
  std::string camera_name;
  std::string state;
  std::string mode;
  std::optional<std::int64_t> accepted_tag_id;
  std::int32_t stamp_sec{0};
  std::uint32_t stamp_nanosec{0};
  double input_fps{0.0};
  double display_fps{0.0};
  std::size_t target_samples{0};
  std::vector<std::int64_t> configured_tag_ids;
  std::vector<OverlayFusionRow> fusion_rows;
};

/// Draws the detections, a detection table and a fusion table on a scaled copy of a BGR image.
cv::Mat render_debug_overlay(
  const cv::Mat & image, const std::vector<TagDetection> & detections,
  const CameraIntrinsics & intrinsics, const OverlayStatus & status, double scale_factor);

}  // namespace online_camera_calibration
