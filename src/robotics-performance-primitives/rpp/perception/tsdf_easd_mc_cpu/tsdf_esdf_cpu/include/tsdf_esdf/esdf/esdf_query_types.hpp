// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_ESDF_ESDF_QUERY_TYPES_HPP
#define TSDF_ESDF_ESDF_ESDF_QUERY_TYPES_HPP

#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <tsdf_esdf/field/voxel_flags.hpp>

namespace tsdf_esdf
{

struct Vec3f
{
  float x;
  float y;
  float z;
};

enum EsdfQueryStatus : std::uint8_t
{
  EsdfQueryValid = 1u << 0,
  EsdfQueryOutside = 1u << 1,
  EsdfQueryBoundary = 1u << 2,
  EsdfQueryUnknown = 1u << 3,
  EsdfQueryMasked = 1u << 4,
  EsdfQueryInvalid = 1u << 5,
  EsdfQueryInvalidGradient = 1u << 6,
  EsdfQueryInvalidInput = 1u << 7
};

struct EsdfFieldMetadata
{
  static const std::uint64_t kFlagLayoutVersion = 1u;
  static const std::uint64_t kInterpolationPolicyVersion = 1u;
  static const std::uint64_t kSignConventionVersion = 1u;

  int nx;
  int ny;
  int nz;
  float voxel_size_m;
  Vec3f origin_m;
  std::string frame_id;
  std::uint64_t field_version;
  std::uint64_t flag_layout_version;
  std::uint64_t interpolation_policy_version;
  std::uint64_t sign_convention_version;
};

struct EsdfQueryResult
{
  float distance_m;
  Vec3f gradient_m_inv;
  std::uint8_t status;
  std::uint8_t containing_voxel_flags;
  std::uint8_t stencil_flags;
  std::int32_t base_x;
  std::int32_t base_y;
  std::int32_t base_z;
  std::size_t base_voxel_index;
  std::uint64_t field_version;

  // True only when distance, gradient, and all required stencil samples are
  // usable. Consumers should branch on status rather than distance alone.
  bool valid() const { return (status & static_cast<std::uint8_t>(EsdfQueryValid)) != 0u; }
  bool outside() const { return (status & static_cast<std::uint8_t>(EsdfQueryOutside)) != 0u; }
  bool boundary() const { return (status & static_cast<std::uint8_t>(EsdfQueryBoundary)) != 0u; }
  bool unknown() const { return (status & static_cast<std::uint8_t>(EsdfQueryUnknown)) != 0u; }
  bool masked() const { return (status & static_cast<std::uint8_t>(EsdfQueryMasked)) != 0u; }
  bool invalid() const
  {
    return (status & static_cast<std::uint8_t>(EsdfQueryInvalid | EsdfQueryInvalidGradient)) != 0u;
  }
  bool invalidGradient() const
  {
    return (status & static_cast<std::uint8_t>(EsdfQueryInvalidGradient)) != 0u;
  }
  bool invalidInput() const
  {
    return (status & static_cast<std::uint8_t>(EsdfQueryInvalidInput)) != 0u;
  }
  bool occupied() const { return VoxelFlags::has(containing_voxel_flags, VoxelFlags::Occupied); }
  bool free() const { return VoxelFlags::has(containing_voxel_flags, VoxelFlags::Free); }
  bool nearSurface() const
  {
    return VoxelFlags::has(containing_voxel_flags, VoxelFlags::NearSurface);
  }
};

inline EsdfQueryResult invalidEsdfQueryResult(std::uint8_t status, std::uint64_t field_version)
{
  EsdfQueryResult result = {
    std::numeric_limits<float>::infinity(),
    {0.0f, 0.0f, 0.0f},
    status,
    0u,
    0u,
    -1,
    -1,
    -1,
    0u,
    field_version};
  return result;
}

}  // namespace tsdf_esdf

#endif
