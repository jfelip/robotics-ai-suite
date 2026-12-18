// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__MULTIVIEW_POINT_VOXEL_GRID_H_
#define SEMANTIC_VISION_CORE__MULTIVIEW_POINT_VOXEL_GRID_H_

#include <cstddef>
#include <cstdint>
#include <opencv2/core.hpp>
#include <string>
#include <vector>

#include "semantic_vision_core/status.h"

namespace semantic_vision
{

struct VoxelKey3d
{
  std::int64_t x = 0;
  std::int64_t y = 0;
  std::int64_t z = 0;

  bool operator<(const VoxelKey3d & other) const;
  bool operator==(const VoxelKey3d & other) const;
};

struct VoxelPointInput
{
  cv::Vec3d position{0.0, 0.0, 0.0};
  std::string camera_id;
  std::size_t member_index = 0U;
};

struct OccupiedVoxel3d
{
  VoxelKey3d key;
  cv::Vec3d center{0.0, 0.0, 0.0};
  std::size_t source_count = 0U;
  std::vector<std::string> camera_ids;
  std::vector<VoxelPointInput> camera_representatives;
};

Status build_point_voxel_grid(
  const std::vector<VoxelPointInput> & inputs, double voxel_size_m,
  std::vector<OccupiedVoxel3d> & output);

inline Status build_point_voxel_grid(
  const std::vector<VoxelPointInput> & inputs, std::vector<OccupiedVoxel3d> & output)
{
  return build_point_voxel_grid(inputs, 0.01, output);
}

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__MULTIVIEW_POINT_VOXEL_GRID_H_
