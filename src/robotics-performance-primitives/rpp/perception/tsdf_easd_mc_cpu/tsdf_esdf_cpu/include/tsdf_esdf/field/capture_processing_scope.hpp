// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_FIELD_CAPTURE_PROCESSING_SCOPE_HPP
#define TSDF_ESDF_FIELD_CAPTURE_PROCESSING_SCOPE_HPP

#include <cstddef>
#include <tsdf_esdf/field/borrowed_field_scope.hpp>

namespace tsdf_esdf
{

// Loan must provide tryAcquire(count), tsdfData(), weightData(),
// tsdfFlagsData(), esdfData(), esdfFlagsData(), publish(), and release().
// The callback is synchronous and must not retain field references or pointers.
template <typename Loan, typename Callback>
bool processCaptureWithLoanOrOwned(const Grid & grid, Loan * loan, Callback callback)
{
  const std::size_t count = grid.voxelCount();
  if (!loan->tryAcquire(count)) {
    TsdfVolume tsdf(grid);
    EsdfVolume esdf(grid);
    callback(tsdf, esdf, false);
    return false;
  }

  try {
    withBorrowedFields(
      grid, loan->tsdfData(), loan->weightData(), loan->tsdfFlagsData(), loan->esdfData(),
      loan->esdfFlagsData(), count,
      [&](TsdfVolume & tsdf, EsdfVolume & esdf) { callback(tsdf, esdf, true); });
    loan->publish();
  } catch (...) {
    loan->release();
    throw;
  }
  loan->release();
  return true;
}

}  // namespace tsdf_esdf

#endif
