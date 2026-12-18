// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <cassert>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <tsdf_esdf/esdf/esdf_calculator_euclidean.hpp>
#include <tsdf_esdf/field/voxel_flags.hpp>
#include <tsdf_esdf/geometry/grid.hpp>
#include <tsdf_esdf/tsdf/tsdf_robot_mask.hpp>

int main()
{
  using namespace tsdf_esdf;
  const Grid grid(3, 3, 3, 0.1f, Eigen::Vector3f::Zero());
  TsdfVolume volume(grid);
  const std::size_t masked_index = grid.index(1, 1, 1);
  const std::size_t observed_index = grid.index(0, 0, 0);
  volume.tsdfData()[observed_index] = 0.0f;
  volume.weightData()[observed_index] = 1u;
  volume.flagsData()[observed_index] = VoxelFlags::Observed;

  TsdfRobotMask mask(grid);
  mask.setMasked(masked_index, true);
  assert(mask.maskedCount() == 1u);
  mask.apply(&volume);
  assert(volume.weight(masked_index) == 0u);
  assert(std::fabs(volume.tsdf(masked_index) - 1.0f) < 1e-6f);
  assert(VoxelFlags::has(volume.flags(masked_index), VoxelFlags::RobotMask));
  assert(VoxelFlags::has(volume.flags(masked_index), VoxelFlags::Invalid));
  assert(volume.weight(observed_index) == 1u);

  EsdfVolume esdf(grid);
  EsdfCalculatorEuclidean calculator(0.0f);
  calculator.calculate(volume, &esdf);
  assert(VoxelFlags::has(esdf.flags(masked_index), VoxelFlags::RobotMask));
  assert(!VoxelFlags::has(esdf.flags(masked_index), VoxelFlags::Invalid));

  bool rejected = false;
  try {
    mask.setMasked(mask.size(), true);
  } catch (const std::out_of_range &) {
    rejected = true;
  }
  assert(rejected);
  return 0;
}
