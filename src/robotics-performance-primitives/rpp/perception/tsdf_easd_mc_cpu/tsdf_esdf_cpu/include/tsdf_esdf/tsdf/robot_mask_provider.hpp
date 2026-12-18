// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_TSDF_ROBOT_MASK_PROVIDER_HPP
#define TSDF_ESDF_TSDF_ROBOT_MASK_PROVIDER_HPP

#include <cstdint>
#include <string>
#include <tsdf_esdf/field/tsdf_volume.hpp>
#include <tsdf_esdf/geometry/grid.hpp>
#include <tsdf_esdf/tsdf/robot_mask_result.hpp>
#include <tsdf_esdf/tsdf/tsdf_robot_mask.hpp>
#include <vector>

namespace tsdf_esdf
{

struct JointStateContract
{
  std::vector<std::string> names;
  std::vector<double> positions;
  std::uint64_t timestamp_nanoseconds = 0u;
  std::uint64_t sequence = 0u;
};

// ROS-free boundary for a runtime robot model. A ROS adapter may fill the
// state from sensor_msgs/JointState; another system may use its own state type.
// URDF parsing, kinematics, and collision geometry remain outside this core.
class RobotMaskProvider
{
public:
  virtual ~RobotMaskProvider() {}

  // Stable identity of the loaded URDF/geometry/kinematics configuration.
  virtual std::uint64_t modelVersion() const = 0;

  virtual RobotMaskResult makeMask(const Grid & grid, const JointStateContract & state) const = 0;
};

struct RobotMaskApplicationStats
{
  std::size_t provider_calls = 0u;
  std::size_t mask_applications = 0u;
};

// Disabled masking is an explicit fast path: it does not call the provider,
// allocate a mask, or mutate the TSDF workspace.
void applyRobotMaskIfEnabled(
  bool enabled, const RobotMaskProvider * provider, const JointStateContract & state,
  TsdfVolume * tsdf, RobotMaskApplicationStats * stats);

}  // namespace tsdf_esdf

#endif
