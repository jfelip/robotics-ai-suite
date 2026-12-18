// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_GEOMETRY_GRID_HPP
#define TSDF_ESDF_GEOMETRY_GRID_HPP

#include <Eigen/Core>
#include <cstddef>
#include <string>

namespace tsdf_esdf
{

class Grid
{
public:
  Grid(
    int nx, int ny, int nz, float voxel_size_m, const Eigen::Vector3f & origin_m,
    const std::string & frame_id = "unknown");

  int nx() const { return nx_; }
  int ny() const { return ny_; }
  int nz() const { return nz_; }
  float voxelSize() const { return voxel_size_m_; }
  const Eigen::Vector3f & origin() const { return origin_m_; }
  const std::string & frameId() const { return frame_id_; }
  std::size_t voxelCount() const;
  Eigen::Vector3f extent() const;
  Eigen::Vector3f voxelCenter(int x, int y, int z) const;
  bool contains(int x, int y, int z) const;
  bool containsPoint(const Eigen::Vector3f & point_m) const;
  std::size_t index(int x, int y, int z) const;
  void coordinates(std::size_t index, int * x, int * y, int * z) const;

private:
  int nx_;
  int ny_;
  int nz_;
  float voxel_size_m_;
  Eigen::Vector3f origin_m_;
  std::string frame_id_;
};

}  // namespace tsdf_esdf

#endif
