// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <cmath>
#include <limits>
#include <stdexcept>
#include <tsdf_esdf/esdf/esdf_field_generation.hpp>
#include <tsdf_esdf/field/voxel_flags.hpp>

namespace tsdf_esdf
{

namespace
{

std::size_t expectedCount(const EsdfFieldMetadata & metadata)
{
  if (
    metadata.nx <= 0 || metadata.ny <= 0 || metadata.nz <= 0 ||
    !std::isfinite(metadata.voxel_size_m) || metadata.voxel_size_m <= 0.0f ||
    !std::isfinite(metadata.origin_m.x) || !std::isfinite(metadata.origin_m.y) ||
    !std::isfinite(metadata.origin_m.z) || metadata.frame_id.empty()) {
    throw std::invalid_argument("invalid ESDF field metadata");
  }
  const std::size_t nx = static_cast<std::size_t>(metadata.nx);
  const std::size_t ny = static_cast<std::size_t>(metadata.ny);
  const std::size_t nz = static_cast<std::size_t>(metadata.nz);
  if (nx > std::numeric_limits<std::size_t>::max() / ny) {
    throw std::invalid_argument("ESDF field dimensions overflow element count");
  }
  const std::size_t xy = nx * ny;
  if (xy > std::numeric_limits<std::size_t>::max() / nz) {
    throw std::invalid_argument("ESDF field dimensions overflow element count");
  }
  return xy * nz;
}

}  // namespace

EsdfFieldGeneration::EsdfFieldGeneration(
  const EsdfFieldMetadata & metadata, const float * esdf_values, const std::uint8_t * flags,
  std::size_t element_count)
: metadata_(metadata), esdf_(), flags_()
{
  const std::size_t expected = expectedCount(metadata);
  if (element_count != expected || esdf_values == NULL || flags == NULL) {
    throw std::invalid_argument("ESDF generation buffers do not match metadata");
  }
  if (
    metadata.flag_layout_version != EsdfFieldMetadata::kFlagLayoutVersion ||
    metadata.interpolation_policy_version != EsdfFieldMetadata::kInterpolationPolicyVersion ||
    metadata.sign_convention_version != EsdfFieldMetadata::kSignConventionVersion) {
    throw std::invalid_argument("unsupported ESDF semantic version");
  }
  for (std::size_t index = 0u; index < element_count; ++index) {
    if (VoxelFlags::has(flags[index], VoxelFlags::Reserved)) {
      throw std::invalid_argument("reserved ESDF voxel flag is not supported");
    }
  }
  esdf_.assign(esdf_values, esdf_values + element_count);
  flags_.assign(flags, flags + element_count);
}

}  // namespace tsdf_esdf
