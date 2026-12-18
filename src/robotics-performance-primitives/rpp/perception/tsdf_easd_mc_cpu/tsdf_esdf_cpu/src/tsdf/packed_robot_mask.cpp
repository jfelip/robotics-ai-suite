// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <stdexcept>
#include <tsdf_esdf/tsdf/packed_robot_mask.hpp>

namespace tsdf_esdf
{

TsdfRobotMask decodePackedRobotMask(const Grid & grid, const std::vector<std::uint8_t> & payload)
{
  const std::size_t expected_bytes = (grid.voxelCount() + 7u) / 8u;
  if (payload.size() != expected_bytes) {
    throw std::invalid_argument("packed robot mask payload size mismatch");
  }
  if (grid.voxelCount() % 8u != 0u && !payload.empty()) {
    const std::uint8_t unused_bits = static_cast<std::uint8_t>(
      static_cast<unsigned int>(payload.back()) >>
      static_cast<unsigned int>(grid.voxelCount() % 8u));
    if (unused_bits != 0u) {
      throw std::invalid_argument("packed robot mask has nonzero unused bits");
    }
  }

  TsdfRobotMask mask(grid);
  for (std::size_t index = 0u; index < grid.voxelCount(); ++index) {
    const std::size_t byte_index = index / 8u;
    const unsigned int bit_index = static_cast<unsigned int>(index % 8u);
    const bool masked = (payload[byte_index] & static_cast<std::uint8_t>(1u << bit_index)) != 0u;
    mask.setMasked(index, masked);
  }
  return mask;
}

}  // namespace tsdf_esdf
