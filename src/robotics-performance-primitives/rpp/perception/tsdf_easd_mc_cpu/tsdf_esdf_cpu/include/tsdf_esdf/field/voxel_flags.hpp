// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_FIELD_VOXEL_FLAGS_HPP
#define TSDF_ESDF_FIELD_VOXEL_FLAGS_HPP

#include <cstdint>

namespace tsdf_esdf
{
namespace VoxelFlags
{

// The same byte layout is used by the TSDF and ESDF flag arrays, but the
// arrays remain separate. Observed/Unseen describe field availability;
// Free/Occupied/NearSurface describe ESDF classification; RobotMask marks
// geometry excluded before ESDF; Invalid means the associated value must not
// be consumed. Consumers must carry the flag-layout version with products.
enum Value : std::uint8_t
{
  Observed = 1u << 0,
  Unseen = 1u << 1,
  Free = 1u << 2,
  Occupied = 1u << 3,
  NearSurface = 1u << 4,
  RobotMask = 1u << 5,
  Invalid = 1u << 6,
  // Bit 7 is reserved for a future flag; do not reuse it in an experiment
  // silently.
  Reserved = 1u << 7
};

inline bool has(std::uint8_t flags, Value value)
{
  return (flags & static_cast<std::uint8_t>(value)) != 0;
}

}  // namespace VoxelFlags
}  // namespace tsdf_esdf

#endif
