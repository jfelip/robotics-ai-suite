// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_TSDF_TSDF_ROBOT_MASK_HPP
#define TSDF_ESDF_TSDF_TSDF_ROBOT_MASK_HPP

#include <cstddef>
#include <cstdint>
#include <tsdf_esdf/field/tsdf_volume.hpp>
#include <vector>

namespace tsdf_esdf
{

// A pre-ESDF operation for removing known robot geometry from the field.
// The mask is produced by a future robot-model adapter; this class contains
// no ROS, mesh, or kinematics dependency.
class TsdfRobotMask
{
public:
  explicit TsdfRobotMask(const Grid & grid);

  const Grid & grid() const { return grid_; }
  std::size_t size() const { return masked_.size(); }
  bool masked(std::size_t index) const { return masked_[index] != 0u; }
  void setMasked(std::size_t index, bool value);
  std::size_t maskedCount() const;

  // Masked voxels are excluded from ESDF seeds and propagation by making them
  // unobserved and invalid while retaining RobotMask for visualization.
  void apply(TsdfVolume * volume) const;

private:
  Grid grid_;
  std::vector<std::uint8_t> masked_;
};

}  // namespace tsdf_esdf

#endif
