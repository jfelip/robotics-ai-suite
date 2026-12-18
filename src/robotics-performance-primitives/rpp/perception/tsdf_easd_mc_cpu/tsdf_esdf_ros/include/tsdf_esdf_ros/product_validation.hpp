// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_ROS_PRODUCT_VALIDATION_HPP
#define TSDF_ESDF_ROS_PRODUCT_VALIDATION_HPP

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <tsdf_esdf/field/voxel_flags.hpp>
#include <tsdf_esdf_msgs/msg/esdf_product.hpp>
#include <tsdf_esdf_msgs/msg/grid_metadata.hpp>
#include <tsdf_esdf_msgs/msg/tsdf_product.hpp>

namespace tsdf_esdf_ros
{
namespace limits
{
static const std::uint32_t kSchemaVersion = 1u;
static const std::uint64_t kFlagLayoutVersion = 1u;
static const std::size_t kMaxDimension = 512u;
static const std::size_t kMaxVoxels = 8388608u;
static const std::size_t kMaxDenseProductBytes = 536870912u;
}  // namespace limits

inline bool checkedVoxelCount(const tsdf_esdf_msgs::msg::GridMetadata & grid, std::size_t * count)
{
  if (
    count == 0 || grid.nx == 0u || grid.ny == 0u || grid.nz == 0u ||
    grid.nx > limits::kMaxDimension || grid.ny > limits::kMaxDimension ||
    grid.nz > limits::kMaxDimension) {
    return false;
  }
  const std::size_t nx = static_cast<std::size_t>(grid.nx);
  const std::size_t ny = static_cast<std::size_t>(grid.ny);
  const std::size_t nz = static_cast<std::size_t>(grid.nz);
  if (nx > std::numeric_limits<std::size_t>::max() / ny) {
    return false;
  }
  const std::size_t xy = nx * ny;
  if (xy > std::numeric_limits<std::size_t>::max() / nz) {
    return false;
  }
  *count = xy * nz;
  return *count <= limits::kMaxVoxels;
}

inline bool validGrid(const tsdf_esdf_msgs::msg::GridMetadata & grid)
{
  return grid.schema_version == limits::kSchemaVersion &&
         grid.flag_layout_version == limits::kFlagLayoutVersion && grid.configuration_id != 0u &&
         grid.cache_generation != 0u && grid.configuration_commit_sequence != 0u &&
         std::isfinite(grid.voxel_size_m) && grid.voxel_size_m > 0.0f &&
         std::isfinite(grid.origin_m.x) && std::isfinite(grid.origin_m.y) &&
         std::isfinite(grid.origin_m.z) && !grid.frame_id.empty() && grid.frame_id.size() <= 128u;
}

inline bool validFlag(std::uint8_t value)
{
  const std::uint8_t known = static_cast<std::uint8_t>(tsdf_esdf::VoxelFlags::Observed) |
                             static_cast<std::uint8_t>(tsdf_esdf::VoxelFlags::Unseen) |
                             static_cast<std::uint8_t>(tsdf_esdf::VoxelFlags::Free) |
                             static_cast<std::uint8_t>(tsdf_esdf::VoxelFlags::Occupied) |
                             static_cast<std::uint8_t>(tsdf_esdf::VoxelFlags::NearSurface) |
                             static_cast<std::uint8_t>(tsdf_esdf::VoxelFlags::RobotMask) |
                             static_cast<std::uint8_t>(tsdf_esdf::VoxelFlags::Invalid);
  return (value & static_cast<std::uint8_t>(~known)) == 0u;
}

inline bool validByteCount(std::size_t count, std::size_t bytes_per_voxel)
{
  return bytes_per_voxel != 0u && count <= limits::kMaxDenseProductBytes / bytes_per_voxel;
}

inline bool validTsdfArrays(const tsdf_esdf_msgs::msg::TsdfProduct & product, std::size_t count)
{
  if (
    product.tsdf_values.size() != count || product.weights.size() != count ||
    product.flags.size() != count || !product.tsdf_normalized ||
    product.field_instance_id.empty() || product.field_instance_id.size() > 64u ||
    product.product_sequence == 0u || !std::isfinite(product.truncation_distance_m) ||
    product.truncation_distance_m <= 0.0f || product.schema_version != 1u ||
    product.source_view > 1u ||
    (!product.mask_applied &&
     (product.robot_model_version != 0u || product.mask_configuration_version != 0u)) ||
    (product.mask_applied &&
     (product.robot_model_version == 0u || product.mask_configuration_version == 0u))) {
    return false;
  }
  if (!validByteCount(count, sizeof(float) + sizeof(std::uint16_t) + sizeof(std::uint8_t))) {
    return false;
  }
  for (std::size_t i = 0u; i < count; ++i) {
    if (!std::isfinite(product.tsdf_values[i]) || !validFlag(product.flags[i])) {
      return false;
    }
  }
  return true;
}

inline bool validEsdfArrays(const tsdf_esdf_msgs::msg::EsdfProduct & product, std::size_t count)
{
  if (
    product.distances_m.size() != count || product.flags.size() != count ||
    !product.esdf_in_meters || product.schema_version != 1u || product.field_instance_id.empty() ||
    product.field_instance_id.size() > 64u || product.product_sequence == 0u ||
    product.source_tsdf_sequence == 0u || product.cache_generation == 0u) {
    return false;
  }
  if (!validByteCount(count, sizeof(float) + sizeof(std::uint8_t))) {
    return false;
  }
  for (std::size_t i = 0u; i < count; ++i) {
    if (
      !(std::isfinite(product.distances_m[i]) || std::isinf(product.distances_m[i])) ||
      !validFlag(product.flags[i])) {
      return false;
    }
  }
  return true;
}

inline bool sameGrid(
  const tsdf_esdf_msgs::msg::GridMetadata & a, const tsdf_esdf_msgs::msg::GridMetadata & b)
{
  return a.schema_version == b.schema_version && a.nx == b.nx && a.ny == b.ny && a.nz == b.nz &&
         a.voxel_size_m == b.voxel_size_m && a.origin_m.x == b.origin_m.x &&
         a.origin_m.y == b.origin_m.y && a.origin_m.z == b.origin_m.z && a.frame_id == b.frame_id &&
         a.configuration_id == b.configuration_id && a.cache_generation == b.cache_generation &&
         a.configuration_commit_sequence == b.configuration_commit_sequence &&
         a.flag_layout_version == b.flag_layout_version;
}

inline bool validProductPair(
  const tsdf_esdf_msgs::msg::TsdfProduct & tsdf, const tsdf_esdf_msgs::msg::EsdfProduct & esdf,
  std::size_t count)
{
  return validGrid(tsdf.grid) && validGrid(esdf.grid) && sameGrid(tsdf.grid, esdf.grid) &&
         validTsdfArrays(tsdf, count) && validEsdfArrays(esdf, count) &&
         tsdf.field_instance_id == esdf.field_instance_id &&
         tsdf.product_sequence == esdf.product_sequence &&
         tsdf.product_stamp.sec == esdf.product_stamp.sec &&
         tsdf.product_stamp.nanosec == esdf.product_stamp.nanosec &&
         tsdf.mask_applied == esdf.mask_applied &&
         esdf.source_tsdf_sequence == tsdf.product_sequence &&
         esdf.cache_generation == tsdf.grid.cache_generation;
}

// A11 live-camera policy: the declared complete product is the owned TSDF /
// ESDF pair. Surface/mesh data is intentionally not part of this contract yet.
// Robot masking is optional, but when enabled its provenance must be complete.
inline bool validDeclaredLiveProduct(
  const tsdf_esdf_msgs::msg::TsdfProduct & tsdf, const tsdf_esdf_msgs::msg::EsdfProduct & esdf,
  std::size_t count)
{
  return validProductPair(tsdf, esdf, count) &&
         tsdf.provenance.capture_sequence == tsdf.product_sequence &&
         esdf.provenance.capture_sequence == esdf.product_sequence &&
         tsdf.provenance.provider_instance_id != 0u &&
         tsdf.provenance.capture_sequence_epoch != 0u &&
         tsdf.provenance.tf_snapshot_sequence != 0u &&
         tsdf.provenance.calibration_generation != 0u &&
         tsdf.provenance.first_source_stamp.sec >= 0 &&
         tsdf.provenance.last_source_stamp.sec >= 0 &&
         tsdf.provenance.first_source_stamp.sec <= tsdf.provenance.last_source_stamp.sec;
}

}  // namespace tsdf_esdf_ros

#endif
