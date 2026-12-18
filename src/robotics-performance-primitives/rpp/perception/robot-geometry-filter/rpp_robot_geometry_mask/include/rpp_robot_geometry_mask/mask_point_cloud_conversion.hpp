// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstddef>
#include <robot_geometry_mask_msgs/msg/dense_robot_mask.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <string>
#include <vector>
#include <visualization_msgs/msg/marker.hpp>

namespace rpp_robot_geometry_mask
{

struct MaskValidationResult
{
  bool valid{false};
  std::size_t voxel_count{0};
  std::size_t occupied_count{0};
  std::vector<std::size_t> occupied_indices;
  std::string error;
};

MaskValidationResult validate_mask(const robot_geometry_mask_msgs::msg::DenseRobotMask & mask);

sensor_msgs::msg::PointCloud2 mask_to_point_cloud(
  const robot_geometry_mask_msgs::msg::DenseRobotMask & mask, std::size_t max_points = 0);

visualization_msgs::msg::Marker mask_to_bounds_marker(
  const robot_geometry_mask_msgs::msg::DenseRobotMask & mask);

}  // namespace rpp_robot_geometry_mask