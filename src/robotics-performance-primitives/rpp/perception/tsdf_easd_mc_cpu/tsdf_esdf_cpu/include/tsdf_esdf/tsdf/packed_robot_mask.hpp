// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_TSDF_PACKED_ROBOT_MASK_HPP
#define TSDF_ESDF_TSDF_PACKED_ROBOT_MASK_HPP

#include <cstdint>
#include <tsdf_esdf/geometry/grid.hpp>
#include <tsdf_esdf/tsdf/tsdf_robot_mask.hpp>
#include <vector>

namespace tsdf_esdf
{

// ROS/RPP adapters may receive one bit per voxel. Bits are ordered by the
// core's x-fastest linear index: bit 0 of byte 0 is voxel index 0.
TsdfRobotMask decodePackedRobotMask(const Grid & grid, const std::vector<std::uint8_t> & payload);

}  // namespace tsdf_esdf

#endif
