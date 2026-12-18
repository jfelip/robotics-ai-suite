// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_FIELD_BORROWED_FIELD_SCOPE_HPP
#define TSDF_ESDF_FIELD_BORROWED_FIELD_SCOPE_HPP

#include <cstddef>
#include <stdexcept>
#include <tsdf_esdf/field/esdf_volume.hpp>
#include <tsdf_esdf/field/product_views.hpp>
#include <tsdf_esdf/field/tsdf_volume.hpp>

namespace tsdf_esdf
{

// Execute synchronous processing while externally owned field buffers are
// valid. The callback must not retain the volume references or start
// asynchronous work.
template <typename Callback>
void withBorrowedFields(
  const Grid & grid, float * tsdf, std::uint16_t * weight, std::uint8_t * tsdf_flags, float * esdf,
  std::uint8_t * esdf_flags, std::size_t element_count, Callback callback)
{
  TsdfVolume borrowed_tsdf(grid, tsdf, weight, tsdf_flags, element_count);
  EsdfVolume borrowed_esdf(grid, esdf, esdf_flags, element_count);
  callback(borrowed_tsdf, borrowed_esdf);
}

// Preferred overload for externally owned product storage. Validation occurs
// before any core volume is constructed, and the callback is synchronous.
template <typename Callback>
void withBorrowedFields(
  const Grid & grid, const MutableTsdfProductView & tsdf_view,
  const MutableEsdfProductView & esdf_view, Callback callback)
{
  const std::size_t count = grid.voxelCount();
  if (!tsdf_view.validFor(count) || !esdf_view.validFor(count)) {
    throw std::invalid_argument("Borrowed product storage is invalid");
  }
  withBorrowedFields(
    grid, tsdf_view.values.data, tsdf_view.weights.data, tsdf_view.flags.data,
    esdf_view.distances.data, esdf_view.flags.data, count, callback);
}

}  // namespace tsdf_esdf

#endif
