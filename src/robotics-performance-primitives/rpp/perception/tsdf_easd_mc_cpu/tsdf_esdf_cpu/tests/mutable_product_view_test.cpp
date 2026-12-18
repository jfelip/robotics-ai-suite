// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <Eigen/Core>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <tsdf_esdf/field/borrowed_field_scope.hpp>
#include <tsdf_esdf/field/mutable_product_view.hpp>
#include <tsdf_esdf/geometry/grid.hpp>
#include <type_traits>
#include <vector>

int main()
{
  using namespace tsdf_esdf;
  const Grid grid(2, 2, 1, 0.1f, Eigen::Vector3f::Zero());
  const std::size_t count = grid.voxelCount();

  std::vector<float> tsdf_values(count, 0.0f);
  std::vector<std::uint16_t> weights(count, 0u);
  std::vector<std::uint8_t> tsdf_flags(count, 0u);
  std::vector<float> distances(count, 0.0f);
  std::vector<std::uint8_t> esdf_flags(count, 0u);

  MutableTsdfProductView tsdf_view = {
    {tsdf_values.data(), count, tsdf_values.size()},
    {weights.data(), count, weights.size()},
    {tsdf_flags.data(), count, tsdf_flags.size()}};
  MutableEsdfProductView esdf_view = {
    {distances.data(), count, distances.size()}, {esdf_flags.data(), count, esdf_flags.size()}};

  assert(tsdf_view.validFor(count));
  assert(esdf_view.validFor(count));
  assert(tsdf_view.values.capacity == count);
  assert(esdf_view.distances.capacity == count);

  withBorrowedFields(grid, tsdf_view, esdf_view, [&](TsdfVolume & tsdf, EsdfVolume & esdf) {
    assert(!tsdf.ownsStorage());
    assert(!esdf.ownsStorage());
    tsdf.tsdfData()[0] = -0.5f;
    tsdf.weightData()[0] = 7u;
    esdf.esdfData()[0] = 0.25f;
  });

  assert(std::fabs(tsdf_values[0] + 0.5f) < 1e-6f);
  assert(weights[0] == 7u);
  assert(std::fabs(distances[0] - 0.25f) < 1e-6f);

  MutableEsdfProductView insufficient_capacity = {
    {distances.data(), count, count - 1u}, {esdf_flags.data(), count, count}};
  assert(!insufficient_capacity.validFor(count));

  bool rejected = false;
  try {
    withBorrowedFields(grid, tsdf_view, insufficient_capacity, [](TsdfVolume &, EsdfVolume &) {});
  } catch (const std::invalid_argument &) {
    rejected = true;
  }
  assert(rejected);

  MutableEsdfProductView null_nonempty = {
    {static_cast<float *>(NULL), count, count}, {esdf_flags.data(), count, count}};
  assert(!null_nonempty.validFor(count));

  MutableEsdfProductView empty = {
    {static_cast<float *>(NULL), 0u, 0u}, {static_cast<std::uint8_t *>(NULL), 0u, 0u}};
  assert(empty.validFor(0u));

  static_assert(
    std::is_trivially_copyable<MutableEsdfProductView>::value,
    "a product view must not own storage");
  return 0;
}
