// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <Eigen/Geometry>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>

namespace online_camera_calibration
{

struct PoseSample
{
  Eigen::Isometry3d pose{Eigen::Isometry3d::Identity()};
  double reprojection_rms_px{0.0};
  std::int64_t timestamp_ns{0};
};

struct FusedPose
{
  Eigen::Isometry3d pose{Eigen::Isometry3d::Identity()};
  std::size_t sample_count{0};
  std::size_t inlier_count{0};
  double translation_spread_m{0.0};
  double rotation_spread_rad{0.0};
  double translation_mean_deviation_m{0.0};
  double translation_p95_deviation_m{0.0};
  double translation_p99_deviation_m{0.0};
  double rotation_mean_deviation_rad{0.0};
  double rotation_p95_deviation_rad{0.0};
  double rotation_p99_deviation_rad{0.0};
  double reprojection_rms_px{0.0};
};

class PoseFusionWindow
{
public:
  PoseFusionWindow(std::size_t capacity, std::int64_t duration_ns);

  void clear();
  void add(PoseSample sample);
  void expire(std::int64_t now_timestamp_ns);
  std::optional<FusedPose> fuse(std::size_t minimum_inliers, double outlier_percentile) const;
  std::size_t size() const { return samples_.size(); }

private:
  std::size_t capacity_;
  std::int64_t duration_ns_;
  std::deque<PoseSample> samples_;
};

}  // namespace online_camera_calibration