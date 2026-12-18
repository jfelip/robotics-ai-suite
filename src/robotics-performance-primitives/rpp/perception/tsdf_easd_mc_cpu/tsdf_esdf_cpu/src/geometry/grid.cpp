// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <cmath>
#include <limits>
#include <stdexcept>
#include <tsdf_esdf/geometry/grid.hpp>

namespace tsdf_esdf
{

Grid::Grid(
  int nx, int ny, int nz, float voxel_size_m, const Eigen::Vector3f & origin_m,
  const std::string & frame_id)
: nx_(nx), ny_(ny), nz_(nz), voxel_size_m_(voxel_size_m), origin_m_(origin_m), frame_id_(frame_id)
{
  if (
    nx <= 0 || ny <= 0 || nz <= 0 || !std::isfinite(voxel_size_m) || !origin_m.allFinite() ||
    !(voxel_size_m > 0.0f) || frame_id.empty()) {
    throw std::invalid_argument("Grid dimensions and voxel size must be positive");
  }
}

std::size_t Grid::voxelCount() const
{
  const std::size_t x = static_cast<std::size_t>(nx_);
  const std::size_t y = static_cast<std::size_t>(ny_);
  const std::size_t z = static_cast<std::size_t>(nz_);
  if (x > std::numeric_limits<std::size_t>::max() / y) {
    throw std::overflow_error("Grid voxel count overflows size_t");
  }
  const std::size_t xy = x * y;
  if (xy > std::numeric_limits<std::size_t>::max() / z) {
    throw std::overflow_error("Grid voxel count overflows size_t");
  }
  return xy * z;
}

Eigen::Vector3f Grid::extent() const
{
  return Eigen::Vector3f(
    static_cast<float>(nx_) * voxel_size_m_, static_cast<float>(ny_) * voxel_size_m_,
    static_cast<float>(nz_) * voxel_size_m_);
}

Eigen::Vector3f Grid::voxelCenter(int x, int y, int z) const
{
  if (!contains(x, y, z)) {
    throw std::out_of_range("Grid voxel coordinate is outside the grid");
  }
  return origin_m_ + voxel_size_m_ * Eigen::Vector3f(
                                       static_cast<float>(x) + 0.5f, static_cast<float>(y) + 0.5f,
                                       static_cast<float>(z) + 0.5f);
}

bool Grid::contains(int x, int y, int z) const
{
  return x >= 0 && x < nx_ && y >= 0 && y < ny_ && z >= 0 && z < nz_;
}

bool Grid::containsPoint(const Eigen::Vector3f & point_m) const
{
  const Eigen::Vector3f local = (point_m - origin_m_) / voxel_size_m_;
  return local.x() >= 0.0f && local.y() >= 0.0f && local.z() >= 0.0f &&
         local.x() < static_cast<float>(nx_) && local.y() < static_cast<float>(ny_) &&
         local.z() < static_cast<float>(nz_);
}

std::size_t Grid::index(int x, int y, int z) const
{
  if (!contains(x, y, z)) {
    throw std::out_of_range("Grid voxel coordinate is outside the grid");
  }
  return static_cast<std::size_t>(x) +
         static_cast<std::size_t>(nx_) *
           (static_cast<std::size_t>(y) +
            static_cast<std::size_t>(ny_) * static_cast<std::size_t>(z));
}

void Grid::coordinates(std::size_t index_value, int * x, int * y, int * z) const
{
  if (x == NULL || y == NULL || z == NULL || index_value >= voxelCount()) {
    throw std::out_of_range("Invalid grid index or output pointer");
  }
  const std::size_t plane = static_cast<std::size_t>(nx_) * static_cast<std::size_t>(ny_);
  *z = static_cast<int>(index_value / plane);
  const std::size_t remainder = index_value % plane;
  *y = static_cast<int>(remainder / static_cast<std::size_t>(nx_));
  *x = static_cast<int>(remainder % static_cast<std::size_t>(nx_));
}

}  // namespace tsdf_esdf
