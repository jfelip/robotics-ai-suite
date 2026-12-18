// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <Eigen/Core>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <tsdf_esdf/field/esdf_volume.hpp>
#include <tsdf_esdf/field/tsdf_volume.hpp>
#include <tsdf_esdf/field/voxel_flags.hpp>
#include <tsdf_esdf/geometry/grid.hpp>
#include <type_traits>
#include <vector>

int main()
{
  using namespace tsdf_esdf;
  const Grid grid(2, 2, 1, 0.1f, Eigen::Vector3f::Zero());
  const std::size_t count = grid.voxelCount();
  std::vector<float> tsdf(count, -0.25f);
  std::vector<std::uint16_t> weights(count, 9u);
  std::vector<std::uint8_t> tsdf_flags(count, VoxelFlags::Observed);
  float * const tsdf_address = tsdf.data();
  std::uint16_t * const weight_address = weights.data();
  std::uint8_t * const tsdf_flags_address = tsdf_flags.data();
  {
    TsdfVolume borrowed_tsdf(grid, tsdf_address, weight_address, tsdf_flags_address, count);
    assert(!borrowed_tsdf.ownsStorage());
    assert(borrowed_tsdf.tsdfData() == tsdf_address);
    assert(borrowed_tsdf.weightData() == weight_address);
    assert(borrowed_tsdf.flagsData() == tsdf_flags_address);
    borrowed_tsdf.reset();
    assert(std::fabs(tsdf[0] - 1.0f) < 1e-6f);
    assert(weights[0] == 0u && tsdf_flags[0] == 0u);
    borrowed_tsdf.tsdfData()[0] = -0.5f;
    borrowed_tsdf.weightData()[0] = 3u;
  }
  assert(tsdf.data() == tsdf_address && weights.data() == weight_address);
  assert(std::fabs(tsdf[0] + 0.5f) < 1e-6f && weights[0] == 3u);

  std::vector<float> esdf(count, 0.0f);
  std::vector<std::uint8_t> esdf_flags(count, VoxelFlags::Observed);
  float * const esdf_address = esdf.data();
  std::uint8_t * const esdf_flags_address = esdf_flags.data();
  {
    EsdfVolume borrowed_esdf(grid, esdf_address, esdf_flags_address, count);
    assert(!borrowed_esdf.ownsStorage());
    assert(borrowed_esdf.esdfData() == esdf_address);
    assert(borrowed_esdf.flagsData() == esdf_flags_address);
    borrowed_esdf.reset();
    assert(std::isinf(esdf[0]) && esdf_flags[0] == 0u);
    borrowed_esdf.esdfData()[0] = 0.25f;
  }
  assert(esdf.data() == esdf_address && std::fabs(esdf[0] - 0.25f) < 1e-6f);

  static_assert(
    !std::is_copy_constructible<TsdfVolume>::value, "borrowed TSDF storage must not be copied");
  static_assert(
    !std::is_move_constructible<TsdfVolume>::value, "borrowed TSDF storage must not be moved");
  static_assert(
    !std::is_copy_constructible<EsdfVolume>::value, "borrowed ESDF storage must not be copied");
  static_assert(
    !std::is_move_constructible<EsdfVolume>::value, "borrowed ESDF storage must not be moved");

  bool threw = false;
  try {
    TsdfVolume invalid(grid, tsdf.data(), weights.data(), tsdf_flags.data(), count - 1u);
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  assert(threw);
  return 0;
}
