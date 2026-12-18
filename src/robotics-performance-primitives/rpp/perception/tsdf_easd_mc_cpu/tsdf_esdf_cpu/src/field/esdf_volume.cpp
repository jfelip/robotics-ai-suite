// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <limits>
#include <stdexcept>
#include <tsdf_esdf/field/esdf_volume.hpp>

namespace tsdf_esdf
{

EsdfVolume::EsdfVolume(const Grid & grid)
: grid_(grid),
  esdf_owned_(grid.voxelCount(), std::numeric_limits<float>::infinity()),
  flags_owned_(grid.voxelCount(), 0),
  esdf_data_(esdf_owned_.data()),
  flags_data_(flags_owned_.data())
{
}

EsdfVolume::EsdfVolume(
  const Grid & grid, float * esdf, std::uint8_t * flags, std::size_t element_count)
: grid_(grid), esdf_owned_(), flags_owned_(), esdf_data_(esdf), flags_data_(flags)
{
  if (element_count != grid.voxelCount() || esdf == NULL || flags == NULL) {
    throw std::invalid_argument("External ESDF buffers do not match grid");
  }
}

void EsdfVolume::reset()
{
  std::fill(esdf_data_, esdf_data_ + size(), std::numeric_limits<float>::infinity());
  std::fill(flags_data_, flags_data_ + size(), static_cast<std::uint8_t>(0));
}

}  // namespace tsdf_esdf
