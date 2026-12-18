// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <stdexcept>
#include <tsdf_esdf/field/tsdf_volume.hpp>

namespace tsdf_esdf
{

TsdfVolume::TsdfVolume(const Grid & grid)
: grid_(grid),
  tsdf_owned_(grid.voxelCount(), 1.0f),
  weight_owned_(grid.voxelCount(), 0),
  flags_owned_(grid.voxelCount(), 0),
  tsdf_data_(tsdf_owned_.data()),
  weight_data_(weight_owned_.data()),
  flags_data_(flags_owned_.data())
{
}

TsdfVolume::TsdfVolume(
  const Grid & grid, float * tsdf, std::uint16_t * weight, std::uint8_t * flags,
  std::size_t element_count)
: grid_(grid),
  tsdf_owned_(),
  weight_owned_(),
  flags_owned_(),
  tsdf_data_(tsdf),
  weight_data_(weight),
  flags_data_(flags)
{
  if (element_count != grid.voxelCount() || tsdf == NULL || weight == NULL || flags == NULL) {
    throw std::invalid_argument("External TSDF buffers do not match grid");
  }
}

void TsdfVolume::reset()
{
  std::fill(tsdf_data_, tsdf_data_ + size(), 1.0f);
  std::fill(weight_data_, weight_data_ + size(), static_cast<std::uint16_t>(0));
  std::fill(flags_data_, flags_data_ + size(), static_cast<std::uint8_t>(0));
}

}  // namespace tsdf_esdf
