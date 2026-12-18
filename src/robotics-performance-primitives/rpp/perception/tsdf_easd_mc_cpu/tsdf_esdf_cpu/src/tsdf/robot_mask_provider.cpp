// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <cmath>
#include <set>
#include <stdexcept>
#include <tsdf_esdf/tsdf/robot_mask_provider.hpp>

namespace tsdf_esdf
{

void applyRobotMaskIfEnabled(
  bool enabled, const RobotMaskProvider * provider, const JointStateContract & state,
  TsdfVolume * tsdf, RobotMaskApplicationStats * stats)
{
  if (tsdf == 0 || stats == 0) {
    throw std::invalid_argument("robot mask application requires outputs");
  }
  if (!enabled) {
    return;
  }
  if (provider == 0) {
    throw std::invalid_argument("enabled robot masking requires a provider");
  }
  if (state.names.size() != state.positions.size()) {
    throw std::invalid_argument("joint state names and positions must match");
  }
  std::set<std::string> joint_names;
  for (std::size_t index = 0u; index < state.names.size(); ++index) {
    if (
      state.names[index].empty() || !std::isfinite(state.positions[index]) ||
      !joint_names.insert(state.names[index]).second) {
      throw std::invalid_argument("joint state contains invalid or duplicate joints");
    }
  }
  const RobotMaskResult result = provider->makeMask(tsdf->grid(), state);
  ++stats->provider_calls;
  const Grid & mask_grid = result.mask.grid();
  if (
    mask_grid.nx() != tsdf->grid().nx() || mask_grid.ny() != tsdf->grid().ny() ||
    mask_grid.nz() != tsdf->grid().nz() || mask_grid.frameId() != tsdf->grid().frameId()) {
    throw std::invalid_argument("robot mask result grid mismatch");
  }
  if (
    result.robot_model_version == 0u || result.robot_model_version != provider->modelVersion() ||
    result.mask_configuration_version == 0u ||
    result.joint_state_timestamp_nanoseconds != state.timestamp_nanoseconds ||
    result.joint_state_sequence != state.sequence) {
    throw std::invalid_argument("robot mask result provenance mismatch");
  }
  result.mask.apply(tsdf);
  ++stats->mask_applications;
}

}  // namespace tsdf_esdf