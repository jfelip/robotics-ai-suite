// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <cmath>
#include <limits>
#include <queue>
#include <stdexcept>
#include <tsdf_esdf/esdf/esdf_calculator_wavefront.hpp>
#include <tsdf_esdf/field/voxel_flags.hpp>
#include <vector>

namespace tsdf_esdf
{
namespace
{

bool sameGrid(const Grid & left, const Grid & right)
{
  const Eigen::Vector3f origin_delta = left.origin() - right.origin();
  return left.nx() == right.nx() && left.ny() == right.ny() && left.nz() == right.nz() &&
         left.frameId() == right.frameId() &&
         std::fabs(left.voxelSize() - right.voxelSize()) <= 1e-7f &&
         origin_delta.squaredNorm() <= 1e-14f;
}

bool signChangeSeed(const TsdfVolume & tsdf, std::size_t index)
{
  const Grid & grid = tsdf.grid();
  int x = 0;
  int y = 0;
  int z = 0;
  grid.coordinates(index, &x, &y, &z);
  const float value = tsdf.tsdf(index);
  static const int offsets[6][3] = {{-1, 0, 0}, {1, 0, 0},  {0, -1, 0},
                                    {0, 1, 0},  {0, 0, -1}, {0, 0, 1}};
  if (!std::isfinite(value) || std::fabs(value) <= std::numeric_limits<float>::epsilon()) {
    return false;
  }
  for (const auto & offset : offsets) {
    const int nx = x + offset[0];
    const int ny = y + offset[1];
    const int nz = z + offset[2];
    if (!grid.contains(nx, ny, nz)) {
      continue;
    }
    const std::size_t neighbor = grid.index(nx, ny, nz);
    if (
      tsdf.weight(neighbor) != 0u && VoxelFlags::has(tsdf.flags(neighbor), VoxelFlags::Observed) &&
      !VoxelFlags::has(tsdf.flags(neighbor), VoxelFlags::RobotMask) &&
      std::isfinite(tsdf.tsdf(neighbor)) &&
      ((value < 0.0f && tsdf.tsdf(neighbor) > 0.0f) ||
       (value > 0.0f && tsdf.tsdf(neighbor) < 0.0f))) {
      return true;
    }
  }
  return false;
}

std::size_t observedNeighborCount(const TsdfVolume & tsdf, std::size_t index)
{
  const Grid & grid = tsdf.grid();
  int x = 0;
  int y = 0;
  int z = 0;
  grid.coordinates(index, &x, &y, &z);
  static const int offsets[6][3] = {{-1, 0, 0}, {1, 0, 0},  {0, -1, 0},
                                    {0, 1, 0},  {0, 0, -1}, {0, 0, 1}};
  std::size_t count = 0u;
  for (const auto & offset : offsets) {
    const int nx = x + offset[0];
    const int ny = y + offset[1];
    const int nz = z + offset[2];
    if (
      grid.contains(nx, ny, nz) && tsdf.weight(grid.index(nx, ny, nz)) != 0u &&
      VoxelFlags::has(tsdf.flags(grid.index(nx, ny, nz)), VoxelFlags::Observed) &&
      !VoxelFlags::has(tsdf.flags(grid.index(nx, ny, nz)), VoxelFlags::RobotMask)) {
      ++count;
    }
  }
  return count;
}

bool hasSeedSupport(const TsdfVolume & tsdf, std::size_t index, std::size_t minimum_seed_neighbors)
{
  return minimum_seed_neighbors == 0u ||
         observedNeighborCount(tsdf, index) >= minimum_seed_neighbors;
}

struct QueueEntry
{
  std::size_t index;
};

}  // namespace

EsdfCalculatorWavefront::EsdfCalculatorWavefront(
  float surface_threshold, EsdfSeedPolicy seed_policy, std::size_t minimum_seed_neighbors)
: surface_threshold_(surface_threshold),
  seed_policy_(seed_policy),
  minimum_seed_neighbors_(minimum_seed_neighbors)
{
  if (!std::isfinite(surface_threshold) || surface_threshold < 0.0f) {
    throw std::invalid_argument("surface threshold must be finite and non-negative");
  }
}

EsdfWavefrontStats EsdfCalculatorWavefront::calculate(
  const TsdfVolume & tsdf, EsdfVolume * esdf) const
{
  if (esdf == NULL) {
    throw std::invalid_argument("ESDF output volume must not be null");
  }
  if (!sameGrid(tsdf.grid(), esdf->grid())) {
    throw std::invalid_argument("TSDF and ESDF grids must match");
  }

  esdf->reset();
  const Grid & grid = tsdf.grid();
  const std::size_t count = grid.voxelCount();
  std::vector<std::size_t> distance_steps(count, 0u);
  std::vector<bool> queued(count, false);
  std::queue<QueueEntry> frontier;
  EsdfWavefrontStats stats = {0u, 0u, 0u};
  bool has_threshold_seed = false;
  for (std::size_t index = 0u; index < count; ++index) {
    if (
      tsdf.weight(index) != 0u && VoxelFlags::has(tsdf.flags(index), VoxelFlags::Observed) &&
      !VoxelFlags::has(tsdf.flags(index), VoxelFlags::RobotMask) &&
      std::isfinite(tsdf.tsdf(index)) && std::fabs(tsdf.tsdf(index)) <= surface_threshold_ &&
      hasSeedSupport(tsdf, index, minimum_seed_neighbors_)) {
      has_threshold_seed = true;
      break;
    }
  }

  for (std::size_t index = 0u; index < count; ++index) {
    const bool robot_masked = VoxelFlags::has(tsdf.flags(index), VoxelFlags::RobotMask);
    if (robot_masked) {
      esdf->flagsData()[index] =
        static_cast<std::uint8_t>(VoxelFlags::Observed | VoxelFlags::Free | VoxelFlags::RobotMask);
      continue;
    }
    if (tsdf.weight(index) == 0u || !VoxelFlags::has(tsdf.flags(index), VoxelFlags::Observed)) {
      esdf->flagsData()[index] =
        static_cast<std::uint8_t>(VoxelFlags::Unseen | VoxelFlags::Invalid);
      continue;
    }

    const float value = tsdf.tsdf(index);
    if (!std::isfinite(value)) {
      esdf->flagsData()[index] =
        static_cast<std::uint8_t>(VoxelFlags::Observed | VoxelFlags::Invalid);
      continue;
    }
    std::uint8_t flags = VoxelFlags::Observed;
    if (value < 0.0f) {
      flags = static_cast<std::uint8_t>(flags | VoxelFlags::Occupied);
    } else {
      flags = static_cast<std::uint8_t>(flags | VoxelFlags::Free);
    }
    const bool threshold_seed = std::fabs(value) <= surface_threshold_ &&
                                hasSeedSupport(tsdf, index, minimum_seed_neighbors_);
    const bool transition_seed =
      !has_threshold_seed && seed_policy_ == EsdfSeedPolicy::ThresholdOrSignChange &&
      signChangeSeed(tsdf, index) && hasSeedSupport(tsdf, index, minimum_seed_neighbors_);
    if (threshold_seed || transition_seed) {
      flags = static_cast<std::uint8_t>(flags | VoxelFlags::NearSurface);
      frontier.push(QueueEntry{index});
      queued[index] = true;
      ++stats.seed_voxels;
    } else if (value < 0.0f) {
      flags = static_cast<std::uint8_t>(flags | VoxelFlags::Occupied);
    } else {
      flags = static_cast<std::uint8_t>(flags | VoxelFlags::Free);
    }
    esdf->flagsData()[index] = flags;
  }

  static const int offsets[6][3] = {{-1, 0, 0}, {1, 0, 0},  {0, -1, 0},
                                    {0, 1, 0},  {0, 0, -1}, {0, 0, 1}};

  while (!frontier.empty()) {
    const QueueEntry current = frontier.front();
    frontier.pop();
    int current_x = 0;
    int current_y = 0;
    int current_z = 0;
    grid.coordinates(current.index, &current_x, &current_y, &current_z);
    const std::size_t next_distance = distance_steps[current.index] + 1u;

    for (const auto & offset : offsets) {
      const int neighbor_x = current_x + offset[0];
      const int neighbor_y = current_y + offset[1];
      const int neighbor_z = current_z + offset[2];
      if (!grid.contains(neighbor_x, neighbor_y, neighbor_z)) {
        continue;
      }
      const std::size_t neighbor_index = grid.index(neighbor_x, neighbor_y, neighbor_z);
      const bool robot_masked = VoxelFlags::has(tsdf.flags(neighbor_index), VoxelFlags::RobotMask);
      if (
        queued[neighbor_index] ||
        (!robot_masked && (tsdf.weight(neighbor_index) == 0u ||
                           !VoxelFlags::has(tsdf.flags(neighbor_index), VoxelFlags::Observed)))) {
        continue;
      }
      queued[neighbor_index] = true;
      distance_steps[neighbor_index] = next_distance;
      frontier.push(QueueEntry{neighbor_index});
      ++stats.propagated_voxels;
    }
  }

  for (std::size_t index = 0u; index < count; ++index) {
    if (!queued[index]) {
      continue;
    }
    const float magnitude = static_cast<float>(distance_steps[index]) * grid.voxelSize();
    const bool robot_masked = VoxelFlags::has(tsdf.flags(index), VoxelFlags::RobotMask);
    const float sign = !robot_masked && tsdf.tsdf(index) < 0.0f ? -1.0f : 1.0f;
    esdf->esdfData()[index] = sign * magnitude;
    ++stats.valid_voxels;
  }

  for (std::size_t index = 0u; index < count; ++index) {
    const bool robot_masked = VoxelFlags::has(tsdf.flags(index), VoxelFlags::RobotMask);
    if ((robot_masked || tsdf.weight(index) != 0u) && !queued[index]) {
      esdf->flagsData()[index] =
        static_cast<std::uint8_t>(esdf->flags(index) | VoxelFlags::Invalid);
      esdf->esdfData()[index] = std::numeric_limits<float>::infinity();
    }
  }

  return stats;
}

}  // namespace tsdf_esdf
