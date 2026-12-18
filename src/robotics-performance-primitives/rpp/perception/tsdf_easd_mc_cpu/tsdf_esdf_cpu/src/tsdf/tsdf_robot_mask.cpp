// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <cmath>
#include <stdexcept>
#include <tsdf_esdf/field/voxel_flags.hpp>
#include <tsdf_esdf/tsdf/tsdf_robot_mask.hpp>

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

}  // namespace

TsdfRobotMask::TsdfRobotMask(const Grid & grid) : grid_(grid), masked_(grid.voxelCount(), 0u) {}

void TsdfRobotMask::setMasked(std::size_t index, bool value)
{
  if (index >= masked_.size()) {
    throw std::out_of_range("robot mask index out of range");
  }
  masked_[index] = value ? 1u : 0u;
}

std::size_t TsdfRobotMask::maskedCount() const
{
  std::size_t count = 0u;
  for (const std::uint8_t value : masked_) {
    count += value != 0u ? 1u : 0u;
  }
  return count;
}

void TsdfRobotMask::apply(TsdfVolume * volume) const
{
  if (volume == NULL) {
    throw std::invalid_argument("TSDF volume must not be null");
  }
  if (!sameGrid(grid_, volume->grid())) {
    throw std::invalid_argument("Robot mask and TSDF grids must match");
  }
  for (std::size_t index = 0u; index < masked_.size(); ++index) {
    if (masked_[index] == 0u) {
      continue;
    }
    volume->weightData()[index] = 0u;
    volume->tsdfData()[index] = 1.0f;
    volume->flagsData()[index] =
      static_cast<std::uint8_t>(VoxelFlags::Unseen | VoxelFlags::Invalid | VoxelFlags::RobotMask);
  }
}

}  // namespace tsdf_esdf
