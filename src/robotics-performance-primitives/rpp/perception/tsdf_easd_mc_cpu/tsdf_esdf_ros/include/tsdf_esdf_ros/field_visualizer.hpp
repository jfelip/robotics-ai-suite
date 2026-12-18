// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_ROS_FIELD_VISUALIZER_HPP
#define TSDF_ESDF_ROS_FIELD_VISUALIZER_HPP

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <tsdf_esdf_msgs/msg/esdf_product.hpp>
#include <tsdf_esdf_msgs/msg/tsdf_product.hpp>
#include <tsdf_esdf_ros/product_validation.hpp>
#include <vector>

namespace tsdf_esdf_ros
{

enum class VisualizerView
{
  kRaw,
  kMasked
};
enum class VisualizerChannel
{
  kTsdf,
  kEsdf,
  kWeight,
  kFlags
};

struct RenderColor
{
  float r;
  float g;
  float b;
};

struct RenderConfig
{
  VisualizerView view;
  VisualizerChannel channel;
  std::uint32_t decimation;
  std::uint32_t min_x;
  std::uint32_t min_y;
  std::uint32_t min_z;
  std::uint32_t max_x;
  std::uint32_t max_y;
  std::uint32_t max_z;
  std::size_t max_samples;
  bool show_unseen;

  RenderConfig()
  : view(VisualizerView::kRaw),
    channel(VisualizerChannel::kTsdf),
    decimation(1u),
    min_x(0u),
    min_y(0u),
    min_z(0u),
    max_x(0u),
    max_y(0u),
    max_z(0u),
    max_samples(0u),
    show_unseen(false)
  {
  }
};

struct RenderVoxel
{
  std::uint32_t x;
  std::uint32_t y;
  std::uint32_t z;
  float world_x;
  float world_y;
  float world_z;
  float scalar;
  std::uint8_t flags;
  RenderColor color;
};

struct FieldRenderSnapshot
{
  std::shared_ptr<const std::vector<RenderVoxel>> voxels;
  std::string field_instance_id;
  std::string frame_id;
  builtin_interfaces::msg::Time product_stamp;
  std::uint64_t product_sequence;
  std::uint64_t configuration_id;
  std::uint64_t cache_generation;
  VisualizerView view;
  VisualizerChannel channel;
};

inline RenderColor statusColor(std::uint8_t flags)
{
  const std::uint8_t robot_mask = static_cast<std::uint8_t>(tsdf_esdf::VoxelFlags::RobotMask);
  const std::uint8_t invalid = static_cast<std::uint8_t>(tsdf_esdf::VoxelFlags::Invalid);
  const std::uint8_t unseen = static_cast<std::uint8_t>(tsdf_esdf::VoxelFlags::Unseen);
  const std::uint8_t near_surface = static_cast<std::uint8_t>(tsdf_esdf::VoxelFlags::NearSurface);
  const std::uint8_t occupied = static_cast<std::uint8_t>(tsdf_esdf::VoxelFlags::Occupied);
  const std::uint8_t free = static_cast<std::uint8_t>(tsdf_esdf::VoxelFlags::Free);
  if ((flags & robot_mask) != 0u) return {1.0f, 0.0f, 1.0f};
  if ((flags & (invalid | unseen)) != 0u) return {0.45f, 0.45f, 0.45f};
  if ((flags & near_surface) != 0u) return {1.0f, 1.0f, 0.0f};
  if ((flags & occupied) != 0u) return {1.0f, 0.0f, 0.0f};
  if ((flags & free) != 0u) return {0.0f, 0.8f, 0.8f};
  return {0.65f, 0.65f, 0.65f};
}

inline std::uint64_t renderTimeNanoseconds(const builtin_interfaces::msg::Time & stamp)
{
  if (stamp.sec < 0 || stamp.nanosec >= 1000000000u) return 0u;
  return static_cast<std::uint64_t>(stamp.sec) * 1000000000ull + stamp.nanosec;
}

inline std::shared_ptr<const FieldRenderSnapshot> makeRenderResult(
  const tsdf_esdf_msgs::msg::TsdfProduct & tsdf, const RenderConfig & config,
  const std::shared_ptr<std::vector<RenderVoxel>> & voxels)
{
  std::shared_ptr<FieldRenderSnapshot> result(new FieldRenderSnapshot());
  result->voxels = voxels;
  result->field_instance_id = tsdf.field_instance_id;
  result->frame_id = tsdf.grid.frame_id;
  result->product_stamp = tsdf.product_stamp;
  result->product_sequence = tsdf.product_sequence;
  result->configuration_id = tsdf.grid.configuration_id;
  result->cache_generation = tsdf.grid.cache_generation;
  result->view = config.view;
  result->channel = config.channel;
  return result;
}

class RenderRateLimiter
{
public:
  explicit RenderRateLimiter(std::uint64_t minimum_period_nanoseconds = 0u)
  : minimum_period_nanoseconds_(minimum_period_nanoseconds), last_stamp_(0u)
  {
  }

  void setMinimumPeriodNanoseconds(std::uint64_t period)
  {
    minimum_period_nanoseconds_ = period;
    last_stamp_ = 0u;
  }

  bool allow(const builtin_interfaces::msg::Time & stamp)
  {
    const std::uint64_t current = renderTimeNanoseconds(stamp);
    if (
      current == 0u ||
      (last_stamp_ != 0u &&
       (current < last_stamp_ || current - last_stamp_ < minimum_period_nanoseconds_))) {
      return false;
    }
    last_stamp_ = current;
    return true;
  }

private:
  std::uint64_t minimum_period_nanoseconds_;
  std::uint64_t last_stamp_;
};

inline std::shared_ptr<const FieldRenderSnapshot> makeRenderSnapshot(
  const tsdf_esdf_msgs::msg::TsdfProduct & tsdf, const tsdf_esdf_msgs::msg::EsdfProduct & esdf,
  const RenderConfig & config)
{
  std::size_t count = 0u;
  if (!checkedVoxelCount(tsdf.grid, &count) || !validProductPair(tsdf, esdf, count))
    throw std::invalid_argument("invalid field visualizer product pair");
  if (config.decimation == 0u)
    throw std::invalid_argument("invalid field visualizer sampling config");
  if (config.min_x > config.max_x || config.min_y > config.max_y || config.min_z > config.max_z)
    throw std::invalid_argument("invalid field visualizer ROI ordering");
  if (config.view == VisualizerView::kMasked && !tsdf.mask_applied)
    throw std::invalid_argument("masked view requires masked product");
  if (config.view == VisualizerView::kRaw && tsdf.mask_applied)
    throw std::invalid_argument("raw view requires unmasked product");
  if (
    config.max_x >= tsdf.grid.nx || config.max_y >= tsdf.grid.ny || config.max_z >= tsdf.grid.nz) {
    throw std::invalid_argument("render ROI exceeds grid");
  }
  std::shared_ptr<std::vector<RenderVoxel>> voxels(new std::vector<RenderVoxel>());
  voxels->reserve(
    config.max_samples == 0u ? count : std::min<std::size_t>(config.max_samples, count));
  for (std::uint32_t z = config.min_z; z <= config.max_z; ++z) {
    for (std::uint32_t y = config.min_y; y <= config.max_y; ++y) {
      for (std::uint32_t x = config.min_x; x <= config.max_x; ++x) {
        if (
          ((x - config.min_x) % config.decimation) != 0u ||
          ((y - config.min_y) % config.decimation) != 0u ||
          ((z - config.min_z) % config.decimation) != 0u)
          continue;
        if (config.max_samples != 0u && voxels->size() == config.max_samples)
          return makeRenderResult(tsdf, config, voxels);
        const std::size_t index =
          static_cast<std::size_t>(x) +
          static_cast<std::size_t>(tsdf.grid.nx) *
            (static_cast<std::size_t>(y) + static_cast<std::size_t>(tsdf.grid.ny) * z);
        const std::uint8_t flags =
          (config.channel == VisualizerChannel::kEsdf) ? esdf.flags[index] : tsdf.flags[index];
        // Visibility is determined by TSDF support, not ESDF classification.
        // An ESDF voxel may be Invalid while its corresponding TSDF sample is
        // observed before a safe distance classification is available.
        const std::uint8_t support_flags = tsdf.flags[index];
        const std::uint8_t invalid = static_cast<std::uint8_t>(tsdf_esdf::VoxelFlags::Invalid);
        const std::uint8_t unseen = static_cast<std::uint8_t>(tsdf_esdf::VoxelFlags::Unseen);
        const bool zero_weight_unseen = (support_flags & unseen) != 0u && tsdf.weights[index] == 0u;
        if (!config.show_unseen && ((support_flags & invalid) != 0u || zero_weight_unseen))
          continue;
        RenderVoxel voxel;
        voxel.x = x;
        voxel.y = y;
        voxel.z = z;
        voxel.world_x =
          tsdf.grid.origin_m.x + (static_cast<float>(x) + 0.5f) * tsdf.grid.voxel_size_m;
        voxel.world_y =
          tsdf.grid.origin_m.y + (static_cast<float>(y) + 0.5f) * tsdf.grid.voxel_size_m;
        voxel.world_z =
          tsdf.grid.origin_m.z + (static_cast<float>(z) + 0.5f) * tsdf.grid.voxel_size_m;
        voxel.flags = flags;
        voxel.color = statusColor(voxel.flags);
        voxel.scalar = 0.0f;
        if (config.channel == VisualizerChannel::kTsdf)
          voxel.scalar = tsdf.tsdf_values[index];
        else if (config.channel == VisualizerChannel::kEsdf)
          voxel.scalar = esdf.distances_m[index];
        else if (config.channel == VisualizerChannel::kWeight)
          voxel.scalar = static_cast<float>(tsdf.weights[index]);
        else
          voxel.scalar = static_cast<float>(voxel.flags);
        voxels->push_back(voxel);
      }
    }
  }
  return makeRenderResult(tsdf, config, voxels);
}

class FieldVisualizerStore
{
public:
  FieldVisualizerStore() : active_(), accepted_count_(0u), rejected_count_(0u), last_rejection_() {}

  bool replace(
    const tsdf_esdf_msgs::msg::TsdfProduct & tsdf, const tsdf_esdf_msgs::msg::EsdfProduct & esdf,
    const RenderConfig & config)
  {
    std::shared_ptr<const FieldRenderSnapshot> candidate;
    try {
      candidate = makeRenderSnapshot(tsdf, esdf, config);
    } catch (const std::exception & error) {
      ++rejected_count_;
      last_rejection_ = error.what();
      return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    const std::shared_ptr<const FieldRenderSnapshot> current = std::atomic_load(&active_);
    if (
      current && current->field_instance_id == candidate->field_instance_id &&
      candidate->product_sequence <= current->product_sequence) {
      ++rejected_count_;
      last_rejection_ = "stale or duplicate render product";
      return false;
    }
    std::atomic_store(&active_, candidate);
    ++accepted_count_;
    return true;
  }

  std::shared_ptr<const FieldRenderSnapshot> acquire() const { return std::atomic_load(&active_); }
  std::uint64_t acceptedCount() const { return accepted_count_; }
  std::uint64_t rejectedCount() const { return rejected_count_; }
  const std::string & lastRejection() const { return last_rejection_; }

private:
  mutable std::mutex mutex_;
  std::shared_ptr<const FieldRenderSnapshot> active_;
  std::uint64_t accepted_count_;
  std::uint64_t rejected_count_;
  std::string last_rejection_;
};

}  // namespace tsdf_esdf_ros

#endif
