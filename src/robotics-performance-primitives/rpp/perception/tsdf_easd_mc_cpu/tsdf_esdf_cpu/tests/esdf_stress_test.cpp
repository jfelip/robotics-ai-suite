// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <Eigen/Core>
#include <algorithm>
#include <cassert>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <tsdf_esdf/esdf/esdf_calculator_euclidean.hpp>
#include <tsdf_esdf/esdf/esdf_calculator_wavefront.hpp>
#include <tsdf_esdf/field/voxel_flags.hpp>
#include <vector>

namespace
{

struct Seed
{
  int x;
  int y;
  int z;
};

float expectedDistance(
  const tsdf_esdf::Grid & grid, int x, int y, int z, const std::vector<Seed> & seeds,
  bool euclidean, float sign)
{
  float best = std::numeric_limits<float>::infinity();
  for (const Seed & seed : seeds) {
    const float dx = static_cast<float>(x - seed.x);
    const float dy = static_cast<float>(y - seed.y);
    const float dz = static_cast<float>(z - seed.z);
    const float distance = euclidean ? std::sqrt(dx * dx + dy * dy + dz * dz)
                                     : std::fabs(dx) + std::fabs(dy) + std::fabs(dz);
    best = std::min(best, distance);
  }
  return sign * best * grid.voxelSize();
}

void requireNear(float actual, float expected) { assert(std::fabs(actual - expected) <= 1e-5f); }

}  // namespace

int main()
{
  using namespace tsdf_esdf;

  struct Dimensions
  {
    int nx;
    int ny;
    int nz;
    float voxel_size;
  };
  const Dimensions cases[] = {
    {1, 1, 1, 0.05f}, {2, 3, 4, 0.10f}, {3, 5, 2, 0.20f}, {4, 4, 4, 0.07f},
    {5, 3, 7, 0.15f}, {8, 6, 5, 0.11f}, {9, 2, 3, 0.25f},
  };

  std::size_t checked_voxels = 0u;
  for (const Dimensions & dimensions : cases) {
    const Grid grid(
      dimensions.nx, dimensions.ny, dimensions.nz, dimensions.voxel_size, Eigen::Vector3f::Zero());
    TsdfVolume tsdf(grid);
    std::vector<Seed> seeds;
    seeds.push_back(Seed{0, 0, 0});
    const Seed opposite = {dimensions.nx - 1, dimensions.ny - 1, dimensions.nz - 1};
    if (opposite.x != 0 || opposite.y != 0 || opposite.z != 0) {
      seeds.push_back(opposite);
    }
    if (dimensions.nx > 2 && dimensions.ny > 2 && dimensions.nz > 2) {
      seeds.push_back(Seed{dimensions.nx / 2, dimensions.ny / 2, dimensions.nz / 2});
    }
    for (std::size_t index = 0u; index < tsdf.size(); ++index) {
      int x = 0;
      int y = 0;
      int z = 0;
      grid.coordinates(index, &x, &y, &z);
      bool is_seed = false;
      for (const Seed & seed : seeds) {
        is_seed = is_seed || (x == seed.x && y == seed.y && z == seed.z);
      }
      tsdf.tsdfData()[index] = is_seed ? 0.0f : ((x + y + z) % 2 == 0 ? 1.0f : -1.0f);
      tsdf.weightData()[index] = 1u;
      tsdf.flagsData()[index] = VoxelFlags::Observed;
      ++checked_voxels;
    }

    EsdfVolume wavefront_result(grid);
    EsdfVolume euclidean_result(grid);
    const EsdfWavefrontStats wavefront_stats =
      EsdfCalculatorWavefront().calculate(tsdf, &wavefront_result);
    const EsdfEuclideanStats euclidean_stats =
      EsdfCalculatorEuclidean().calculate(tsdf, &euclidean_result);
    assert(wavefront_stats.seed_voxels == seeds.size());
    assert(euclidean_stats.seed_voxels == seeds.size());
    assert(wavefront_stats.valid_voxels == tsdf.size());
    assert(euclidean_stats.valid_voxels == tsdf.size());

    for (std::size_t index = 0u; index < tsdf.size(); ++index) {
      int x = 0;
      int y = 0;
      int z = 0;
      grid.coordinates(index, &x, &y, &z);
      const float sign = tsdf.tsdf(index) < 0.0f ? -1.0f : 1.0f;
      requireNear(
        wavefront_result.esdf(index), expectedDistance(grid, x, y, z, seeds, false, sign));
      requireNear(euclidean_result.esdf(index), expectedDistance(grid, x, y, z, seeds, true, sign));
      ++checked_voxels;
    }
  }

  const Grid masked_grid(6, 5, 4, 0.1f, Eigen::Vector3f::Zero());
  TsdfVolume masked_tsdf(masked_grid);
  for (std::size_t index = 0u; index < masked_tsdf.size(); ++index) {
    masked_tsdf.tsdfData()[index] = 1.0f;
    masked_tsdf.weightData()[index] = 1u;
    masked_tsdf.flagsData()[index] = VoxelFlags::Observed;
  }
  const std::size_t seed_index = masked_grid.index(3, 2, 2);
  masked_tsdf.tsdfData()[seed_index] = 0.0f;
  masked_tsdf.weightData()[masked_grid.index(0, 0, 0)] = 0u;
  masked_tsdf.flagsData()[masked_grid.index(0, 0, 0)] = VoxelFlags::Unseen;
  EsdfVolume masked_wavefront(masked_grid);
  EsdfVolume masked_euclidean(masked_grid);
  EsdfCalculatorWavefront().calculate(masked_tsdf, &masked_wavefront);
  EsdfCalculatorEuclidean().calculate(masked_tsdf, &masked_euclidean);
  assert(!std::isfinite(masked_wavefront.esdf(masked_grid.index(0, 0, 0))));
  assert(!std::isfinite(masked_euclidean.esdf(masked_grid.index(0, 0, 0))));
  assert(VoxelFlags::has(masked_wavefront.flags(masked_grid.index(0, 0, 0)), VoxelFlags::Invalid));
  assert(VoxelFlags::has(masked_euclidean.flags(masked_grid.index(0, 0, 0)), VoxelFlags::Invalid));

  const Grid empty_grid(4, 3, 2, 0.1f, Eigen::Vector3f::Zero());
  TsdfVolume empty_tsdf(empty_grid);
  EsdfVolume empty_wavefront(empty_grid);
  EsdfVolume empty_euclidean(empty_grid);
  const EsdfWavefrontStats empty_wavefront_stats =
    EsdfCalculatorWavefront().calculate(empty_tsdf, &empty_wavefront);
  const EsdfEuclideanStats empty_euclidean_stats =
    EsdfCalculatorEuclidean().calculate(empty_tsdf, &empty_euclidean);
  assert(empty_wavefront_stats.seed_voxels == 0u);
  assert(empty_euclidean_stats.seed_voxels == 0u);
  assert(empty_wavefront_stats.valid_voxels == 0u);
  assert(empty_euclidean_stats.valid_voxels == 0u);

  std::cout << std::fixed << std::setprecision(0) << "ESDF stress tests passed; dimension cases "
            << (sizeof(cases) / sizeof(cases[0])) << ", checked voxels " << checked_voxels << "\n";
  return 0;
}
