// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <tsdf_esdf/esdf/esdf_calculator_euclidean.hpp>
#include <tsdf_esdf/field/voxel_flags.hpp>
#include <vector>

namespace tsdf_esdf
{
namespace
{

bool sameGrid(const Grid & left, const Grid & right)
{
  const Eigen::Vector3f delta = left.origin() - right.origin();
  return left.nx() == right.nx() && left.ny() == right.ny() && left.nz() == right.nz() &&
         left.frameId() == right.frameId() &&
         std::fabs(left.voxelSize() - right.voxelSize()) <= 1e-7f && delta.squaredNorm() <= 1e-14f;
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

void transformLine(std::vector<float> * line)
{
  const std::size_t count = line->size();
  if (count == 0u) {
    return;
  }
  const float infinity = std::numeric_limits<float>::infinity();
  std::size_t first = 0u;
  while (first < count && !std::isfinite((*line)[first])) {
    ++first;
  }
  if (first == count) {
    return;
  }
  std::vector<std::size_t> parabola(count, 0u);
  std::vector<float> boundaries(count + 1u, 0.0f);
  std::size_t lower = 0u;
  parabola[0u] = first;
  boundaries.at(0u) = -infinity;
  boundaries.at(1u) = infinity;
  for (std::size_t index = first + 1u; index < count; ++index) {
    if (!std::isfinite((*line)[index])) {
      continue;
    }
    while (lower > 0u) {
      const std::size_t previous = parabola[lower];
      const float numerator = ((*line)[index] + static_cast<float>(index * index)) -
                              ((*line)[previous] + static_cast<float>(previous * previous));
      const float denominator = 2.0f * static_cast<float>(index - previous);
      const float intersection = numerator / denominator;
      if (intersection > boundaries[lower]) {
        break;
      }
      --lower;
    }
    const std::size_t previous = parabola[lower];
    const float numerator = ((*line)[index] + static_cast<float>(index * index)) -
                            ((*line)[previous] + static_cast<float>(previous * previous));
    const float denominator = 2.0f * static_cast<float>(index - previous);
    boundaries[lower + 1u] = numerator / denominator;
    parabola[++lower] = index;
    boundaries[lower + 1u] = infinity;
  }

  std::vector<float> transformed(count, infinity);
  std::size_t active = 0u;
  for (std::size_t index = 0u; index < count; ++index) {
    while (boundaries[active + 1u] < static_cast<float>(index)) {
      ++active;
    }
    const float delta = static_cast<float>(index) - static_cast<float>(parabola[active]);
    transformed[index] = delta * delta + (*line)[parabola[active]];
  }
  *line = transformed;
}

}  // namespace

EsdfCalculatorEuclidean::EsdfCalculatorEuclidean(
  float surface_threshold, EsdfSeedPolicy seed_policy, std::size_t minimum_seed_neighbors)
: surface_threshold_(surface_threshold),
  seed_policy_(seed_policy),
  minimum_seed_neighbors_(minimum_seed_neighbors)
{
  if (!std::isfinite(surface_threshold) || surface_threshold < 0.0f) {
    throw std::invalid_argument("surface threshold must be finite and non-negative");
  }
}

EsdfEuclideanStats EsdfCalculatorEuclidean::calculate(
  const TsdfVolume & tsdf, EsdfVolume * esdf) const
{
  if (esdf == NULL) {
    throw std::invalid_argument("ESDF output volume must not be null");
  }
  if (!sameGrid(tsdf.grid(), esdf->grid())) {
    throw std::invalid_argument("TSDF and ESDF grids must match");
  }

  const Grid & grid = tsdf.grid();
  const std::size_t count = grid.voxelCount();
  typedef std::chrono::steady_clock Clock;
  const auto elapsed_ms = [](const Clock::time_point & start, const Clock::time_point & end) {
    return std::chrono::duration<double, std::milli>(end - start).count();
  };
  const float infinity = std::numeric_limits<float>::infinity();
  std::vector<float> distances(count, infinity);
  std::size_t seed_count = 0u;
  const Clock::time_point seed_start = Clock::now();
  esdf->reset();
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
    if (!std::isfinite(tsdf.tsdf(index))) {
      esdf->flagsData()[index] =
        static_cast<std::uint8_t>(VoxelFlags::Observed | VoxelFlags::Invalid);
      continue;
    }
    std::uint8_t flags = VoxelFlags::Observed;
    if (tsdf.tsdf(index) < 0.0f) {
      flags = static_cast<std::uint8_t>(flags | VoxelFlags::Occupied);
    } else {
      flags = static_cast<std::uint8_t>(flags | VoxelFlags::Free);
    }
    const bool threshold_seed = std::fabs(tsdf.tsdf(index)) <= surface_threshold_ &&
                                hasSeedSupport(tsdf, index, minimum_seed_neighbors_);
    const bool transition_seed =
      !has_threshold_seed && seed_policy_ == EsdfSeedPolicy::ThresholdOrSignChange &&
      signChangeSeed(tsdf, index) && hasSeedSupport(tsdf, index, minimum_seed_neighbors_);
    if (threshold_seed || transition_seed) {
      flags = static_cast<std::uint8_t>(flags | VoxelFlags::NearSurface);
      distances[index] = 0.0f;
      ++seed_count;
    }
    esdf->flagsData()[index] = flags;
  }
  const double seed_flags_ms = elapsed_ms(seed_start, Clock::now());

  const std::size_t line_length =
    static_cast<std::size_t>(std::max(grid.nx(), std::max(grid.ny(), grid.nz())));
  std::vector<float> line(line_length, infinity);
  const Clock::time_point transform_x_start = Clock::now();
  for (int z = 0; z < grid.nz(); ++z) {
    for (int y = 0; y < grid.ny(); ++y) {
      line.resize(static_cast<std::size_t>(grid.nx()));
      for (int x = 0; x < grid.nx(); ++x) {
        line[static_cast<std::size_t>(x)] = distances[grid.index(x, y, z)];
      }
      transformLine(&line);
      for (int x = 0; x < grid.nx(); ++x) {
        distances[grid.index(x, y, z)] = line[static_cast<std::size_t>(x)];
      }
    }
  }
  const double transform_x_ms = elapsed_ms(transform_x_start, Clock::now());
  const Clock::time_point transform_y_start = Clock::now();
  for (int z = 0; z < grid.nz(); ++z) {
    for (int x = 0; x < grid.nx(); ++x) {
      line.resize(static_cast<std::size_t>(grid.ny()));
      for (int y = 0; y < grid.ny(); ++y) {
        line[static_cast<std::size_t>(y)] = distances[grid.index(x, y, z)];
      }
      transformLine(&line);
      for (int y = 0; y < grid.ny(); ++y) {
        distances[grid.index(x, y, z)] = line[static_cast<std::size_t>(y)];
      }
    }
  }
  const double transform_y_ms = elapsed_ms(transform_y_start, Clock::now());
  const Clock::time_point transform_z_start = Clock::now();
  for (int y = 0; y < grid.ny(); ++y) {
    for (int x = 0; x < grid.nx(); ++x) {
      line.resize(static_cast<std::size_t>(grid.nz()));
      for (int z = 0; z < grid.nz(); ++z) {
        line[static_cast<std::size_t>(z)] = distances[grid.index(x, y, z)];
      }
      transformLine(&line);
      for (int z = 0; z < grid.nz(); ++z) {
        distances[grid.index(x, y, z)] = line[static_cast<std::size_t>(z)];
      }
    }
  }
  const double transform_z_ms = elapsed_ms(transform_z_start, Clock::now());

  std::size_t valid_count = 0u;
  const Clock::time_point finalize_start = Clock::now();
  for (std::size_t index = 0u; index < count; ++index) {
    const bool robot_masked = VoxelFlags::has(tsdf.flags(index), VoxelFlags::RobotMask);
    if (
      (!robot_masked &&
       (tsdf.weight(index) == 0u || !VoxelFlags::has(tsdf.flags(index), VoxelFlags::Observed))) ||
      !std::isfinite(distances[index])) {
      esdf->flagsData()[index] =
        static_cast<std::uint8_t>(esdf->flags(index) | VoxelFlags::Invalid);
      esdf->esdfData()[index] = infinity;
      continue;
    }
    const float sign = !robot_masked && tsdf.tsdf(index) < 0.0f ? -1.0f : 1.0f;
    esdf->esdfData()[index] = sign * std::sqrt(distances[index]) * grid.voxelSize();
    ++valid_count;
  }
  const double finalize_ms = elapsed_ms(finalize_start, Clock::now());

  EsdfEuclideanStats stats = {
    seed_count,
    valid_count,
    3u,
    line_length * sizeof(float),
    seed_flags_ms,
    transform_x_ms,
    transform_y_ms,
    transform_z_ms,
    finalize_ms};
  return stats;
}

}  // namespace tsdf_esdf
