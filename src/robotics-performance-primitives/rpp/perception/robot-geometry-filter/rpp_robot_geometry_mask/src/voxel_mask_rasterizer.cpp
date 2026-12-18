// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "rpp_robot_geometry_mask/voxel_mask_rasterizer.hpp"

#include <geometric_shapes/aabb.h>

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <vector>

namespace rpp_robot_geometry_mask
{
namespace
{

bool multiply_would_overflow(const std::size_t lhs, const std::size_t rhs)
{
  return rhs != 0U && lhs > std::numeric_limits<std::size_t>::max() / rhs;
}

std::size_t linear_index(
  const std::size_t x, const std::size_t y, const std::size_t z, const std::size_t size_x,
  const std::size_t size_y)
{
  return z * size_y * size_x + y * size_x + x;
}

/// Sets one bit of the packed payload and records the voxel the first time it is set.
void set_voxel(
  std::vector<uint8_t> * data, const std::size_t index, std::vector<std::size_t> * occupied)
{
  const uint8_t bit = static_cast<uint8_t>(1U << (index & 7U));
  uint8_t & byte = (*data)[index >> 3];
  if ((byte & bit) == 0U) {
    byte |= bit;
    occupied->push_back(index);
  }
}

/// Clamps a cell index into the template. Only points on the far faces of a body's
/// bounding box can fall outside, and clamping keeps them inside the template.
Eigen::Array3i clamp_cell(const Eigen::Array3i & cell, const Eigen::Array3i & counts)
{
  return cell.max(Eigen::Array3i::Zero()).min(counts - Eigen::Array3i::Ones());
}

std::size_t template_index(const Eigen::Array3i & cell, const Eigen::Array3i & counts)
{
  return linear_index(
    static_cast<std::size_t>(cell.x()), static_cast<std::size_t>(cell.y()),
    static_cast<std::size_t>(cell.z()), static_cast<std::size_t>(counts.x()),
    static_cast<std::size_t>(counts.y()));
}

}  // namespace

VoxelMaskRasterizer::VoxelMaskRasterizer(
  const VoxelGrid & grid, const std::vector<CollisionBody> & collision_bodies,
  const double local_voxel_size)
: grid_(grid), local_voxel_size_(local_voxel_size)
{
  if (grid_.size_x == 0U || grid_.size_y == 0U || grid_.size_z == 0U) {
    throw std::invalid_argument("voxel grid dimensions must be nonzero");
  }
  if (
    !std::isfinite(grid_.origin_x) || !std::isfinite(grid_.origin_y) ||
    !std::isfinite(grid_.origin_z)) {
    throw std::invalid_argument("voxel grid origin must be finite");
  }
  if (!std::isfinite(grid_.voxel_size) || grid_.voxel_size <= 0.0) {
    throw std::invalid_argument("voxel size must be finite and positive");
  }
  if (!std::isfinite(local_voxel_size_) || local_voxel_size_ <= 0.0) {
    throw std::invalid_argument("local voxel size must be finite and positive");
  }
  if (
    multiply_would_overflow(grid_.size_x, grid_.size_y) ||
    multiply_would_overflow(grid_.size_x * grid_.size_y, grid_.size_z)) {
    throw std::overflow_error("voxel grid size overflows size_t");
  }
  voxel_count_ = grid_.size_x * grid_.size_y * grid_.size_z;
  splat_radius_ = static_cast<std::size_t>(
    std::ceil(std::sqrt(3.0) * local_voxel_size_ / (2.0 * grid_.voxel_size)));
  build_local_templates(collision_bodies);
}

const VoxelGrid & VoxelMaskRasterizer::grid() const { return grid_; }

std::size_t VoxelMaskRasterizer::payload_size() const { return (voxel_count_ + 7U) / 8U; }

double VoxelMaskRasterizer::local_voxel_size() const { return local_voxel_size_; }

std::size_t VoxelMaskRasterizer::local_sample_count() const { return local_sample_count_; }

std::size_t VoxelMaskRasterizer::splat_radius() const { return splat_radius_; }

void VoxelMaskRasterizer::build_local_templates(const std::vector<CollisionBody> & collision_bodies)
{
  const double probe_spacing = grid_.voxel_size * 0.5;
  local_templates_.reserve(collision_bodies.size());
  for (const auto & collision : collision_bodies) {
    if (!collision.body) {
      throw std::invalid_argument("collision body must not be null");
    }
    if (!collision.body->getPose().matrix().isApprox(Eigen::Isometry3d::Identity().matrix())) {
      throw std::invalid_argument("collision bodies must have identity poses while caching");
    }

    bodies::AABB bounds;
    collision.body->computeBoundingBox(bounds);
    const Eigen::Vector3d extent = bounds.max() - bounds.min();
    const Eigen::Array3i local_counts =
      (extent.array() / local_voxel_size_).ceil().cast<int>().max(Eigen::Array3i::Ones());
    const Eigen::Array3i probe_counts =
      (extent.array() / probe_spacing).ceil().cast<int>().max(Eigen::Array3i::Ones());
    const std::size_t local_cell_count = static_cast<std::size_t>(local_counts.x()) *
                                         static_cast<std::size_t>(local_counts.y()) *
                                         static_cast<std::size_t>(local_counts.z());
    std::vector<uint8_t> occupied_local_cells(local_cell_count, 0U);
    for (int z = 0; z < probe_counts.z(); ++z) {
      for (int y = 0; y < probe_counts.y(); ++y) {
        for (int x = 0; x < probe_counts.x(); ++x) {
          const Eigen::Vector3d point =
            bounds.min() + probe_spacing * Eigen::Vector3d(
                                             static_cast<double>(x) + 0.5,
                                             static_cast<double>(y) + 0.5,
                                             static_cast<double>(z) + 0.5);
          if (!collision.body->containsPoint(point)) {
            continue;
          }
          const Eigen::Array3i cell = clamp_cell(
            ((point - bounds.min()) / local_voxel_size_).array().floor().cast<int>(), local_counts);
          occupied_local_cells[template_index(cell, local_counts)] = 1U;
        }
      }
    }

    std::vector<Eigen::Vector3f> local_samples;
    for (int z = 0; z < local_counts.z(); ++z) {
      for (int y = 0; y < local_counts.y(); ++y) {
        for (int x = 0; x < local_counts.x(); ++x) {
          const Eigen::Array3i cell(x, y, z);
          if (occupied_local_cells[template_index(cell, local_counts)] != 0U) {
            const Eigen::Vector3d center =
              bounds.min() + local_voxel_size_ * Eigen::Vector3d(
                                                   static_cast<double>(x) + 0.5,
                                                   static_cast<double>(y) + 0.5,
                                                   static_cast<double>(z) + 0.5);
            local_samples.push_back(center.cast<float>());
          }
        }
      }
    }
    if (local_samples.empty()) {
      throw std::runtime_error("collision geometry produced an empty local voxel template");
    }
    local_sample_count_ += local_samples.size();
    local_templates_.push_back(std::move(local_samples));
  }
}

void VoxelMaskRasterizer::mark_placed_samples(
  const std::vector<CollisionBody> & collision_bodies, std::vector<uint8_t> * data,
  std::vector<std::size_t> * occupied) const
{
  const Eigen::Vector3d origin(grid_.origin_x, grid_.origin_y, grid_.origin_z);
  for (std::size_t body_index = 0; body_index < collision_bodies.size(); ++body_index) {
    const auto & collision = collision_bodies[body_index];
    if (!collision.body) {
      throw std::invalid_argument("collision body must not be null");
    }
    const Eigen::Isometry3d pose = collision.body->getPose();
    for (const Eigen::Vector3f & local_sample : local_templates_[body_index]) {
      const Eigen::Vector3d point = pose * local_sample.cast<double>();
      const Eigen::Array3i cell = ((point - origin) / grid_.voxel_size).array().floor().cast<int>();
      if (
        cell.x() < 0 || cell.y() < 0 || cell.z() < 0 ||
        cell.x() >= static_cast<int>(grid_.size_x) || cell.y() >= static_cast<int>(grid_.size_y) ||
        cell.z() >= static_cast<int>(grid_.size_z)) {
        continue;
      }
      set_voxel(
        data,
        linear_index(
          static_cast<std::size_t>(cell.x()), static_cast<std::size_t>(cell.y()),
          static_cast<std::size_t>(cell.z()), grid_.size_x, grid_.size_y),
        occupied);
    }
  }
}

void VoxelMaskRasterizer::splat_occupied(
  std::vector<uint8_t> * data, std::vector<std::size_t> * occupied) const
{
  // Only the voxels placed before this call are splatted; the splat appends to `occupied`.
  const std::size_t seed_count = occupied->size();
  const int64_t radius = static_cast<int64_t>(splat_radius_);
  for (std::size_t seed_index = 0; seed_index < seed_count; ++seed_index) {
    const std::size_t seed = (*occupied)[seed_index];
    const int64_t x = static_cast<int64_t>(seed % grid_.size_x);
    const std::size_t yz = seed / grid_.size_x;
    const int64_t y = static_cast<int64_t>(yz % grid_.size_y);
    const int64_t z = static_cast<int64_t>(yz / grid_.size_y);
    for (int64_t dz = -radius; dz <= radius; ++dz) {
      for (int64_t dy = -radius; dy <= radius; ++dy) {
        for (int64_t dx = -radius; dx <= radius; ++dx) {
          const int64_t neighbor_x = x + dx;
          const int64_t neighbor_y = y + dy;
          const int64_t neighbor_z = z + dz;
          if (
            neighbor_x < 0 || neighbor_y < 0 || neighbor_z < 0 ||
            neighbor_x >= static_cast<int64_t>(grid_.size_x) ||
            neighbor_y >= static_cast<int64_t>(grid_.size_y) ||
            neighbor_z >= static_cast<int64_t>(grid_.size_z)) {
            continue;
          }
          set_voxel(
            data,
            linear_index(
              static_cast<std::size_t>(neighbor_x), static_cast<std::size_t>(neighbor_y),
              static_cast<std::size_t>(neighbor_z), grid_.size_x, grid_.size_y),
            occupied);
        }
      }
    }
  }
}

RasterizedMask VoxelMaskRasterizer::rasterize(
  const std::vector<CollisionBody> & collision_bodies) const
{
  if (collision_bodies.size() != local_templates_.size()) {
    throw std::invalid_argument("collision body count differs from cached templates");
  }
  RasterizedMask result;
  result.data.assign(payload_size(), 0U);
  std::vector<std::size_t> occupied;
  mark_placed_samples(collision_bodies, &result.data, &occupied);
  splat_occupied(&result.data, &occupied);
  result.occupied_count = occupied.size();
  return result;
}

}  // namespace rpp_robot_geometry_mask
