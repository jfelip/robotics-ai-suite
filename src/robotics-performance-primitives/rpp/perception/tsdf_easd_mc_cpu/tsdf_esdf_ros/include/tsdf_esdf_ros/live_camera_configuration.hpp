// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_ROS_LIVE_CAMERA_CONFIGURATION_HPP
#define TSDF_ESDF_ROS_LIVE_CAMERA_CONFIGURATION_HPP

#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace tsdf_esdf_ros
{

struct LiveCameraConfiguration
{
  std::vector<std::string> camera_ids;
  std::uint32_t grid_nx = 0u;
  std::uint32_t grid_ny = 0u;
  std::uint32_t grid_nz = 0u;
  float voxel_size_m = 0.0f;
  float origin_x_m = 0.0f;
  float origin_y_m = 0.0f;
  float origin_z_m = 0.0f;
  std::string grid_frame_id;
  float tsdf_truncation_distance_m = 0.0f;
  float depth_scale_m = 0.0f;
  std::uint64_t max_skew_nanoseconds = 0u;
  std::uint64_t max_image_age_nanoseconds = 0u;
  std::uint64_t max_tf_age_nanoseconds = 0u;
  std::uint32_t queue_capacity = 0u;
  bool prefer_newest_cohort = false;
  std::uint64_t cache_generation = 0u;
  std::uint64_t calibration_generation = 0u;
  std::string provider_instance;
  std::uint64_t provider_instance_id = 0u;
  std::uint64_t provider_epoch = 0u;

  void validate() const
  {
    if (camera_ids.empty() || camera_ids.size() > 4u) {
      throw std::invalid_argument("camera set must contain one to four cameras");
    }
    for (std::size_t index = 0u; index < camera_ids.size(); ++index) {
      if (camera_ids[index].empty()) {
        throw std::invalid_argument("camera IDs must be non-empty");
      }
      for (std::size_t previous = 0u; previous < index; ++previous) {
        if (camera_ids[index] == camera_ids[previous]) {
          throw std::invalid_argument("camera IDs must be unique");
        }
      }
    }
    if (grid_nx == 0u || grid_ny == 0u || grid_nz == 0u) {
      throw std::invalid_argument("grid dimensions must be positive");
    }
    if (grid_frame_id.empty()) {
      throw std::invalid_argument("grid frame ID must be non-empty");
    }
    if (!std::isfinite(origin_x_m) || !std::isfinite(origin_y_m) || !std::isfinite(origin_z_m)) {
      throw std::invalid_argument("grid origin must be finite");
    }
    if (
      !finitePositive(voxel_size_m) || !finitePositive(tsdf_truncation_distance_m) ||
      !finitePositive(depth_scale_m)) {
      throw std::invalid_argument(
        "voxel size, truncation distance, and depth scale must be positive");
    }
    if (
      max_skew_nanoseconds == 0u || max_image_age_nanoseconds == 0u ||
      max_tf_age_nanoseconds == 0u || queue_capacity == 0u || cache_generation == 0u ||
      calibration_generation == 0u || provider_epoch == 0u) {
      throw std::invalid_argument("runtime limits and generations must be positive");
    }
    if (provider_instance.empty()) {
      throw std::invalid_argument("provider instance must be non-empty");
    }
    if (provider_instance_id == 0u) {
      throw std::invalid_argument("provider instance ID must be positive");
    }
  }

private:
  static bool finitePositive(float value) { return std::isfinite(value) && value > 0.0f; }
};

}  // namespace tsdf_esdf_ros

#endif