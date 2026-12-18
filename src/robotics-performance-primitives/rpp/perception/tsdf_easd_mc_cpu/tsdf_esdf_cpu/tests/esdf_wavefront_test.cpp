// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <Eigen/Core>
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <tsdf_esdf/esdf/esdf_calculator_wavefront.hpp>
#include <tsdf_esdf/field/voxel_flags.hpp>
#include <vector>

namespace
{

void requireNear(float actual, float expected, float tolerance)
{
  assert(std::fabs(actual - expected) <= tolerance);
}

std::vector<float> bruteForceManhattan(const tsdf_esdf::TsdfVolume & tsdf, float threshold)
{
  const tsdf_esdf::Grid & grid = tsdf.grid();
  std::vector<std::size_t> seeds;
  for (std::size_t index = 0u; index < tsdf.size(); ++index) {
    if (
      tsdf.weight(index) != 0u &&
      tsdf_esdf::VoxelFlags::has(tsdf.flags(index), tsdf_esdf::VoxelFlags::Observed) &&
      std::fabs(tsdf.tsdf(index)) <= threshold) {
      seeds.push_back(index);
    }
  }
  std::vector<float> result(tsdf.size(), std::numeric_limits<float>::infinity());
  for (std::size_t index = 0u; index < tsdf.size(); ++index) {
    if (
      tsdf.weight(index) == 0u ||
      !tsdf_esdf::VoxelFlags::has(tsdf.flags(index), tsdf_esdf::VoxelFlags::Observed)) {
      continue;
    }
    int x = 0;
    int y = 0;
    int z = 0;
    grid.coordinates(index, &x, &y, &z);
    int best = std::numeric_limits<int>::max();
    for (const std::size_t seed : seeds) {
      int seed_x = 0;
      int seed_y = 0;
      int seed_z = 0;
      grid.coordinates(seed, &seed_x, &seed_y, &seed_z);
      best = std::min(best, std::abs(x - seed_x) + std::abs(y - seed_y) + std::abs(z - seed_z));
    }
    if (best != std::numeric_limits<int>::max()) {
      const float sign = tsdf.tsdf(index) < 0.0f ? -1.0f : 1.0f;
      result[index] = sign * static_cast<float>(best) * grid.voxelSize();
    }
  }
  return result;
}

}  // namespace

int main()
{
  using namespace tsdf_esdf;

  bool threw = false;
  try {
    EsdfCalculatorWavefront invalid(-0.1f);
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  assert(threw);

  const EsdfCalculatorWavefront calculator;

  const Grid scenario_grid(7, 6, 5, 0.2f, Eigen::Vector3f(-0.7f, -0.6f, -0.5f));
  TsdfVolume scenario_tsdf(scenario_grid);
  for (std::size_t index = 0u; index < scenario_tsdf.size(); ++index) {
    int x = 0;
    int y = 0;
    int z = 0;
    scenario_grid.coordinates(index, &x, &y, &z);
    scenario_tsdf.tsdfData()[index] = 1.0f;
    scenario_tsdf.weightData()[index] = 1u;
    scenario_tsdf.flagsData()[index] = VoxelFlags::Observed;
  }
  scenario_tsdf.tsdfData()[scenario_grid.index(3, 2, 2)] = 0.0f;
  scenario_tsdf.tsdfData()[scenario_grid.index(2, 2, 2)] = -1.0f;
  EsdfVolume scenario_esdf(scenario_grid);
  const EsdfWavefrontStats scenario_stats = calculator.calculate(scenario_tsdf, &scenario_esdf);
  const std::vector<float> scenario_expected = bruteForceManhattan(scenario_tsdf, 0.0f);
  assert(scenario_stats.seed_voxels == 1u);
  for (std::size_t index = 0u; index < scenario_esdf.size(); ++index) {
    requireNear(scenario_esdf.esdf(index), scenario_expected[index], 1e-6f);
  }

  const Grid grid(5, 1, 1, 0.5f, Eigen::Vector3f::Zero());
  TsdfVolume tsdf(grid);
  const float values[5] = {1.0f, 0.5f, 0.0f, -0.5f, -1.0f};
  for (int x = 0; x < 5; ++x) {
    const std::size_t index = grid.index(x, 0, 0);
    tsdf.tsdfData()[index] = values[x];
    tsdf.weightData()[index] = 1u;
    tsdf.flagsData()[index] = VoxelFlags::Observed;
  }

  EsdfVolume esdf(grid);
  const EsdfWavefrontStats stats = calculator.calculate(tsdf, &esdf);
  assert(stats.seed_voxels == 1u);
  assert(stats.propagated_voxels == 4u);
  assert(stats.valid_voxels == 5u);
  requireNear(esdf.esdf(grid.index(0, 0, 0)), 1.0f, 1e-6f);
  requireNear(esdf.esdf(grid.index(1, 0, 0)), 0.5f, 1e-6f);
  requireNear(esdf.esdf(grid.index(2, 0, 0)), 0.0f, 1e-6f);
  requireNear(esdf.esdf(grid.index(3, 0, 0)), -0.5f, 1e-6f);
  requireNear(esdf.esdf(grid.index(4, 0, 0)), -1.0f, 1e-6f);
  assert(VoxelFlags::has(esdf.flags(grid.index(0, 0, 0)), VoxelFlags::Free));
  assert(VoxelFlags::has(esdf.flags(grid.index(2, 0, 0)), VoxelFlags::NearSurface));
  assert(VoxelFlags::has(esdf.flags(grid.index(4, 0, 0)), VoxelFlags::Occupied));

  const Grid unknown_grid(3, 1, 1, 1.0f, Eigen::Vector3f::Zero());
  TsdfVolume unknown_tsdf(unknown_grid);
  unknown_tsdf.tsdfData()[unknown_grid.index(1, 0, 0)] = 0.0f;
  unknown_tsdf.weightData()[unknown_grid.index(1, 0, 0)] = 1u;
  unknown_tsdf.flagsData()[unknown_grid.index(1, 0, 0)] = VoxelFlags::Observed;
  EsdfVolume unknown_esdf(unknown_grid);
  const EsdfWavefrontStats unknown_stats = calculator.calculate(unknown_tsdf, &unknown_esdf);
  assert(unknown_stats.seed_voxels == 1u && unknown_stats.valid_voxels == 1u);
  assert(std::isinf(unknown_esdf.esdf(unknown_grid.index(0, 0, 0))));
  assert(VoxelFlags::has(unknown_esdf.flags(unknown_grid.index(0, 0, 0)), VoxelFlags::Unseen));
  assert(VoxelFlags::has(unknown_esdf.flags(unknown_grid.index(0, 0, 0)), VoxelFlags::Invalid));

  TsdfVolume no_seed_tsdf(grid);
  for (int x = 0; x < 5; ++x) {
    const std::size_t index = grid.index(x, 0, 0);
    no_seed_tsdf.tsdfData()[index] = 1.0f;
    no_seed_tsdf.weightData()[index] = 1u;
    no_seed_tsdf.flagsData()[index] = VoxelFlags::Observed;
  }
  EsdfVolume no_seed_esdf(grid);
  const EsdfWavefrontStats no_seed_stats = calculator.calculate(no_seed_tsdf, &no_seed_esdf);
  assert(no_seed_stats.seed_voxels == 0u && no_seed_stats.valid_voxels == 0u);
  assert(std::isinf(no_seed_esdf.esdf(0u)));
  assert(VoxelFlags::has(no_seed_esdf.flags(0u), VoxelFlags::Invalid));

  const Grid support_grid(3, 1, 1, 1.0f, Eigen::Vector3f::Zero());
  TsdfVolume support_tsdf(support_grid);
  const std::size_t isolated_index = support_grid.index(1, 0, 0);
  support_tsdf.tsdfData()[isolated_index] = 0.0f;
  support_tsdf.weightData()[isolated_index] = 1u;
  support_tsdf.flagsData()[isolated_index] = VoxelFlags::Observed;
  EsdfVolume support_esdf(support_grid);
  const EsdfWavefrontStats support_stats =
    EsdfCalculatorWavefront(0.0f, EsdfSeedPolicy::ThresholdOnly, 1u)
      .calculate(support_tsdf, &support_esdf);
  assert(VoxelFlags::has(support_tsdf.flags(isolated_index), VoxelFlags::Observed));
  assert(support_stats.seed_voxels == 0u);
  assert(support_stats.valid_voxels == 0u);
  assert(VoxelFlags::has(support_esdf.flags(isolated_index), VoxelFlags::Observed));
  assert(VoxelFlags::has(support_esdf.flags(isolated_index), VoxelFlags::Invalid));
  assert(!VoxelFlags::has(support_esdf.flags(isolated_index), VoxelFlags::NearSurface));

  threw = false;
  try {
    calculator.calculate(tsdf, static_cast<EsdfVolume *>(NULL));
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  assert(threw);

  EsdfVolume wrong_grid_esdf(Grid(4, 1, 1, 0.5f, Eigen::Vector3f::Zero()));
  threw = false;
  try {
    calculator.calculate(tsdf, &wrong_grid_esdf);
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  assert(threw);

  std::cout << "Wave 4 wavefront ESDF tests passed\n";
  return 0;
}
