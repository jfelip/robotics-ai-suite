// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "rpp_robot_geometry_mask/mask_point_cloud_conversion.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <geometry_msgs/msg/point.hpp>
#include <limits>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <stdexcept>

namespace rpp_robot_geometry_mask
{
namespace
{

using DenseRobotMask = robot_geometry_mask_msgs::msg::DenseRobotMask;

bool bit_is_set(const std::vector<uint8_t> & data, const std::size_t index)
{
  return (data[index >> 3] & static_cast<uint8_t>(1U << (index & 7U))) != 0U;
}

bool multiply_would_overflow(const std::size_t lhs, const std::size_t rhs)
{
  return rhs != 0U && lhs > std::numeric_limits<std::size_t>::max() / rhs;
}

/// Empty when the frame and encoding are usable.
std::string check_frame_and_encoding(const DenseRobotMask & mask)
{
  if (mask.header.frame_id.empty()) {
    return "mask frame_id must not be empty";
  }
  if (mask.encoding != DenseRobotMask::ENCODING_BITPACKED_LSB0) {
    return "unsupported mask encoding";
  }
  return "";
}

/// Empty when the grid dimensions are nonzero and fit in size_t; sets `voxel_count`.
std::string check_grid_size(const DenseRobotMask & mask, std::size_t * voxel_count)
{
  if (mask.size_x == 0U || mask.size_y == 0U || mask.size_z == 0U) {
    return "mask dimensions must be nonzero";
  }
  const std::size_t size_x = mask.size_x;
  const std::size_t size_y = mask.size_y;
  const std::size_t size_z = mask.size_z;
  if (multiply_would_overflow(size_x, size_y) || multiply_would_overflow(size_x * size_y, size_z)) {
    return "mask voxel count overflows size_t";
  }
  *voxel_count = size_x * size_y * size_z;
  return "";
}

std::string check_payload_size(const DenseRobotMask & mask, const std::size_t voxel_count)
{
  const std::size_t expected_bytes = (voxel_count + 7U) / 8U;
  return mask.data.size() == expected_bytes ? ""
                                            : "mask payload size does not match grid dimensions";
}

/// Empty when voxel size, padding and origin are finite and in range.
std::string check_scalars(const DenseRobotMask & mask)
{
  if (!std::isfinite(mask.voxel_size) || mask.voxel_size <= 0.0F) {
    return "mask voxel_size must be finite and positive";
  }
  if (!std::isfinite(mask.padding) || mask.padding < 0.0F) {
    return "mask padding must be finite and nonnegative";
  }
  if (
    !std::isfinite(mask.origin.x) || !std::isfinite(mask.origin.y) ||
    !std::isfinite(mask.origin.z)) {
    return "mask origin must be finite";
  }
  return "";
}

}  // namespace

MaskValidationResult validate_mask(const DenseRobotMask & mask)
{
  MaskValidationResult result;
  result.error = check_frame_and_encoding(mask);
  if (result.error.empty()) {
    result.error = check_grid_size(mask, &result.voxel_count);
  }
  if (result.error.empty()) {
    result.error = check_payload_size(mask, result.voxel_count);
  }
  if (result.error.empty()) {
    result.error = check_scalars(mask);
  }
  if (!result.error.empty()) {
    return result;
  }

  for (std::size_t index = 0; index < result.voxel_count; ++index) {
    if (bit_is_set(mask.data, index)) {
      result.occupied_indices.push_back(index);
    }
  }
  result.occupied_count = result.occupied_indices.size();
  result.valid = true;
  return result;
}

sensor_msgs::msg::PointCloud2 mask_to_point_cloud(
  const DenseRobotMask & mask, const std::size_t max_points)
{
  const MaskValidationResult validation = validate_mask(mask);
  if (!validation.valid) {
    throw std::invalid_argument(validation.error);
  }

  const std::size_t stride = max_points == 0U || validation.occupied_count <= max_points
                               ? 1U
                               : (validation.occupied_count + max_points - 1U) / max_points;
  const std::size_t output_count =
    validation.occupied_count == 0U ? 0U : (validation.occupied_count + stride - 1U) / stride;

  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header = mask.header;
  cloud.height = 1U;
  cloud.is_dense = true;
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(output_count);

  sensor_msgs::PointCloud2Iterator<float> x_iterator(cloud, "x");
  sensor_msgs::PointCloud2Iterator<float> y_iterator(cloud, "y");
  sensor_msgs::PointCloud2Iterator<float> z_iterator(cloud, "z");

  const std::size_t plane_size = static_cast<std::size_t>(mask.size_x) * mask.size_y;
  std::size_t occupied_index = 0U;
  for (const std::size_t index : validation.occupied_indices) {
    if (occupied_index % stride == 0U) {
      const std::size_t z = index / plane_size;
      const std::size_t within_plane = index % plane_size;
      const std::size_t y = within_plane / mask.size_x;
      const std::size_t x = within_plane % mask.size_x;
      *x_iterator =
        static_cast<float>(mask.origin.x + (static_cast<double>(x) + 0.5) * mask.voxel_size);
      *y_iterator =
        static_cast<float>(mask.origin.y + (static_cast<double>(y) + 0.5) * mask.voxel_size);
      *z_iterator =
        static_cast<float>(mask.origin.z + (static_cast<double>(z) + 0.5) * mask.voxel_size);
      ++x_iterator;
      ++y_iterator;
      ++z_iterator;
    }
    ++occupied_index;
  }
  return cloud;
}

visualization_msgs::msg::Marker mask_to_bounds_marker(const DenseRobotMask & mask)
{
  const MaskValidationResult validation = validate_mask(mask);
  if (!validation.valid) {
    throw std::invalid_argument(validation.error);
  }

  const double minimum_x = mask.origin.x;
  const double minimum_y = mask.origin.y;
  const double minimum_z = mask.origin.z;
  const double maximum_x = minimum_x + static_cast<double>(mask.size_x) * mask.voxel_size;
  const double maximum_y = minimum_y + static_cast<double>(mask.size_y) * mask.voxel_size;
  const double maximum_z = minimum_z + static_cast<double>(mask.size_z) * mask.voxel_size;
  const std::array<geometry_msgs::msg::Point, 8> corners{
    geometry_msgs::msg::Point().set__x(minimum_x).set__y(minimum_y).set__z(minimum_z),
    geometry_msgs::msg::Point().set__x(maximum_x).set__y(minimum_y).set__z(minimum_z),
    geometry_msgs::msg::Point().set__x(maximum_x).set__y(maximum_y).set__z(minimum_z),
    geometry_msgs::msg::Point().set__x(minimum_x).set__y(maximum_y).set__z(minimum_z),
    geometry_msgs::msg::Point().set__x(minimum_x).set__y(minimum_y).set__z(maximum_z),
    geometry_msgs::msg::Point().set__x(maximum_x).set__y(minimum_y).set__z(maximum_z),
    geometry_msgs::msg::Point().set__x(maximum_x).set__y(maximum_y).set__z(maximum_z),
    geometry_msgs::msg::Point().set__x(minimum_x).set__y(maximum_y).set__z(maximum_z)};
  constexpr std::array<std::array<std::size_t, 2>, 12> edges{
    std::array<std::size_t, 2>{0U, 1U},
    {1U, 2U},
    {2U, 3U},
    {3U, 0U},
    {4U, 5U},
    {5U, 6U},
    {6U, 7U},
    {7U, 4U},
    {0U, 4U},
    {1U, 5U},
    {2U, 6U},
    {3U, 7U}};

  visualization_msgs::msg::Marker marker;
  marker.header = mask.header;
  marker.ns = "robot_geometry_mask_bounds";
  marker.id = 0;
  marker.type = visualization_msgs::msg::Marker::LINE_LIST;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose.orientation.w = 1.0;
  marker.scale.x = mask.voxel_size;
  marker.color.r = 1.0F;
  marker.color.g = 0.35F;
  marker.color.b = 0.1F;
  marker.color.a = 0.2F;
  marker.points.reserve(edges.size() * 2U);
  for (const auto & edge : edges) {
    marker.points.push_back(corners[edge[0]]);
    marker.points.push_back(corners[edge[1]]);
  }
  return marker;
}

}  // namespace rpp_robot_geometry_mask
