// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_TSDF_ROBOT_MASK_RESULT_HPP
#define TSDF_ESDF_TSDF_ROBOT_MASK_RESULT_HPP

#include <cstdint>
#include <tsdf_esdf/tsdf/tsdf_robot_mask.hpp>

namespace tsdf_esdf
{

// Owned, middleware-neutral result produced by an RPP-compatible robot-mask
// adapter. The mask is aligned to mask.grid(); provenance is required when a
// consumer matches it to a TSDF capture.
struct RobotMaskResult
{
  explicit RobotMaskResult(const TsdfRobotMask & mask_value) : mask(mask_value) {}

  TsdfRobotMask mask;
  std::uint64_t robot_model_version = 0u;
  std::uint64_t mask_configuration_version = 0u;
  std::uint64_t joint_state_timestamp_nanoseconds = 0u;
  std::uint64_t joint_state_sequence = 0u;
  std::uint64_t generated_timestamp_nanoseconds = 0u;
  std::uint64_t sequence = 0u;
};

}  // namespace tsdf_esdf

#endif
