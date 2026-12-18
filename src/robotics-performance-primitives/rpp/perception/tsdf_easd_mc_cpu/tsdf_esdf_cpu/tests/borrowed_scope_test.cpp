// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <Eigen/Core>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <tsdf_esdf/field/borrowed_field_scope.hpp>
#include <tsdf_esdf/geometry/grid.hpp>
#include <vector>

int main()
{
  using namespace tsdf_esdf;
  const Grid grid(2, 2, 1, 0.1f, Eigen::Vector3f::Zero());
  const std::size_t count = grid.voxelCount();
  std::vector<float> tsdf(count, 0.0f);
  std::vector<std::uint16_t> weights(count, 0u);
  std::vector<std::uint8_t> tsdf_flags(count, 0u);
  std::vector<float> esdf(count, 0.0f);
  std::vector<std::uint8_t> esdf_flags(count, 0u);
  bool callback_ran = false;
  withBorrowedFields(
    grid, tsdf.data(), weights.data(), tsdf_flags.data(), esdf.data(), esdf_flags.data(), count,
    [&](TsdfVolume & borrowed_tsdf, EsdfVolume & borrowed_esdf) {
      callback_ran = true;
      assert(!borrowed_tsdf.ownsStorage());
      assert(!borrowed_esdf.ownsStorage());
      borrowed_tsdf.reset();
      borrowed_esdf.reset();
      borrowed_tsdf.tsdfData()[0] = -0.25f;
      borrowed_esdf.esdfData()[0] = 0.5f;
    });
  assert(callback_ran);
  assert(std::fabs(tsdf[0] + 0.25f) < 1e-6f);
  assert(std::fabs(esdf[0] - 0.5f) < 1e-6f);

  bool threw = false;
  try {
    withBorrowedFields(
      grid, static_cast<float *>(NULL), weights.data(), tsdf_flags.data(), esdf.data(),
      esdf_flags.data(), count, [](TsdfVolume &, EsdfVolume &) {});
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  assert(threw);
  return 0;
}
