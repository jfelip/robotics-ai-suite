// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "rpp_robot_geometry_mask/robot_collision_model.hpp"

namespace rpp_robot_geometry_mask
{

struct VoxelGrid
{
  std::size_t size_x{0};
  std::size_t size_y{0};
  std::size_t size_z{0};
  double origin_x{0.0};
  double origin_y{0.0};
  double origin_z{0.0};
  double voxel_size{0.0};
};

struct RasterizedMask
{
  std::vector<uint8_t> data;
  std::size_t occupied_count{0};
};

class VoxelMaskRasterizer
{
public:
  VoxelMaskRasterizer(
    const VoxelGrid & grid, const std::vector<CollisionBody> & collision_bodies,
    double local_voxel_size);

  const VoxelGrid & grid() const;
  std::size_t payload_size() const;
  double local_voxel_size() const;
  std::size_t local_sample_count() const;
  std::size_t splat_radius() const;
  RasterizedMask rasterize(const std::vector<CollisionBody> & collision_bodies) const;

private:
  void build_local_templates(const std::vector<CollisionBody> & collision_bodies);
  void mark_placed_samples(
    const std::vector<CollisionBody> & collision_bodies, std::vector<uint8_t> * data,
    std::vector<std::size_t> * occupied) const;
  void splat_occupied(std::vector<uint8_t> * data, std::vector<std::size_t> * occupied) const;

  VoxelGrid grid_;
  std::size_t voxel_count_{0};
  double local_voxel_size_{0.0};
  std::size_t local_sample_count_{0};
  std::size_t splat_radius_{0};
  std::vector<std::vector<Eigen::Vector3f>> local_templates_;
};

}  // namespace rpp_robot_geometry_mask