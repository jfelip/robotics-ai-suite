// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_core/multiview_point_voxel_grid.h"

#include <cmath>
#include <limits>
#include <map>

namespace semantic_vision
{
namespace
{

struct VoxelAccumulator
{
  std::size_t source_count = 0U;
  std::map<std::string, VoxelPointInput> representatives;
};

bool finite(const cv::Vec3d & position)
{
  return std::isfinite(position[0]) && std::isfinite(position[1]) && std::isfinite(position[2]);
}

bool quantize_coordinate(double coordinate, double voxel_size_m, std::int64_t & key)
{
  const double quotient = coordinate / voxel_size_m;
  const double floored = std::floor(quotient);
  const long double minimum = static_cast<long double>(std::numeric_limits<std::int64_t>::min());
  const long double maximum = static_cast<long double>(std::numeric_limits<std::int64_t>::max());
  const long double wide_floored = static_cast<long double>(floored);
  if (!std::isfinite(floored) || wide_floored < minimum || wide_floored > maximum) {
    return false;
  }
  key = static_cast<std::int64_t>(floored);
  return true;
}

cv::Vec3d voxel_center(const VoxelKey3d & key, double voxel_size_m)
{
  return cv::Vec3d(
    (static_cast<double>(key.x) + 0.5) * voxel_size_m,
    (static_cast<double>(key.y) + 0.5) * voxel_size_m,
    (static_cast<double>(key.z) + 0.5) * voxel_size_m);
}

long double squared_distance(const cv::Vec3d & position, const cv::Vec3d & center)
{
  const long double dx = static_cast<long double>(position[0]) - center[0];
  const long double dy = static_cast<long double>(position[1]) - center[1];
  const long double dz = static_cast<long double>(position[2]) - center[2];
  return dx * dx + dy * dy + dz * dz;
}

bool coordinate_less(const cv::Vec3d & first, const cv::Vec3d & second)
{
  if (first[0] != second[0]) {
    return first[0] < second[0];
  }
  if (first[1] != second[1]) {
    return first[1] < second[1];
  }
  return first[2] < second[2];
}

bool better_representative(
  const VoxelPointInput & candidate, const VoxelPointInput & current, const cv::Vec3d & center)
{
  const long double candidate_distance = squared_distance(candidate.position, center);
  const long double current_distance = squared_distance(current.position, center);
  if (candidate_distance != current_distance) {
    return candidate_distance < current_distance;
  }
  if (candidate.position != current.position) {
    return coordinate_less(candidate.position, current.position);
  }
  return candidate.member_index < current.member_index;
}

}  // namespace

bool VoxelKey3d::operator<(const VoxelKey3d & other) const
{
  if (x != other.x) {
    return x < other.x;
  }
  if (y != other.y) {
    return y < other.y;
  }
  return z < other.z;
}

bool VoxelKey3d::operator==(const VoxelKey3d & other) const
{
  return x == other.x && y == other.y && z == other.z;
}

Status build_point_voxel_grid(
  const std::vector<VoxelPointInput> & inputs, double voxel_size_m,
  std::vector<OccupiedVoxel3d> & output)
{
  output.clear();
  if (!std::isfinite(voxel_size_m) || voxel_size_m <= 0.0) {
    return Status::error(
      StatusCode::kInvalidArgument, "point voxel size must be finite and greater than zero");
  }

  std::map<VoxelKey3d, VoxelAccumulator> accumulators;
  for (const VoxelPointInput & input : inputs) {
    if (!finite(input.position)) {
      return Status::error(
        StatusCode::kInvalidArgument, "point voxel input positions must be finite");
    }
    if (input.camera_id.empty()) {
      return Status::error(
        StatusCode::kInvalidArgument, "point voxel input camera IDs must not be empty");
    }

    VoxelKey3d key;
    if (
      !quantize_coordinate(input.position[0], voxel_size_m, key.x) ||
      !quantize_coordinate(input.position[1], voxel_size_m, key.y) ||
      !quantize_coordinate(input.position[2], voxel_size_m, key.z)) {
      return Status::error(
        StatusCode::kInvalidArgument, "point voxel key exceeds the fixed-width signed key range");
    }

    VoxelAccumulator & accumulator = accumulators[key];
    ++accumulator.source_count;
    const cv::Vec3d center = voxel_center(key, voxel_size_m);
    const auto found = accumulator.representatives.find(input.camera_id);
    if (found == accumulator.representatives.end()) {
      accumulator.representatives[input.camera_id] = input;
    } else if (better_representative(input, found->second, center)) {
      found->second = input;
    }
  }

  output.reserve(accumulators.size());
  for (const auto & entry : accumulators) {
    OccupiedVoxel3d voxel;
    voxel.key = entry.first;
    voxel.center = voxel_center(entry.first, voxel_size_m);
    voxel.source_count = entry.second.source_count;
    voxel.camera_ids.reserve(entry.second.representatives.size());
    voxel.camera_representatives.reserve(entry.second.representatives.size());
    for (const auto & representative : entry.second.representatives) {
      voxel.camera_ids.push_back(representative.first);
      voxel.camera_representatives.push_back(representative.second);
    }
    output.push_back(voxel);
  }
  return Status::ok();
}

}  // namespace semantic_vision
