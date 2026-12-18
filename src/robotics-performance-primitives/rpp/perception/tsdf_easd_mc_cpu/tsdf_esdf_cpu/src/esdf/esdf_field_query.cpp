// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <cmath>
#include <limits>
#include <stdexcept>
#include <tsdf_esdf/esdf/esdf_field_query.hpp>
#include <tsdf_esdf/field/voxel_flags.hpp>

namespace tsdf_esdf
{
namespace
{

std::size_t indexOf(const EsdfFieldMetadata & metadata, int x, int y, int z)
{
  return static_cast<std::size_t>(x) +
         static_cast<std::size_t>(metadata.nx) *
           (static_cast<std::size_t>(y) +
            static_cast<std::size_t>(metadata.ny) * static_cast<std::size_t>(z));
}

}  // namespace

EsdfFieldQuery::EsdfFieldQuery(const std::shared_ptr<const EsdfFieldGeneration> & generation)
: generation_(generation)
{
  if (!generation_) {
    throw std::invalid_argument("ESDF query requires a field generation");
  }
}

EsdfQueryResult EsdfFieldQuery::query(const Vec3f & point_m) const
{
  const EsdfFieldMetadata & field = metadata();
  const float inv_voxel_size = 1.0f / field.voxel_size_m;
  const float qx = (point_m.x - field.origin_m.x) * inv_voxel_size;
  const float qy = (point_m.y - field.origin_m.y) * inv_voxel_size;
  const float qz = (point_m.z - field.origin_m.z) * inv_voxel_size;
  if (!std::isfinite(point_m.x) || !std::isfinite(point_m.y) || !std::isfinite(point_m.z)) {
    return invalidEsdfQueryResult(
      static_cast<std::uint8_t>(EsdfQueryInvalidInput), field.field_version);
  }
  if (
    !std::isfinite(qx) || !std::isfinite(qy) || !std::isfinite(qz) || qx < 0.0f || qy < 0.0f ||
    qz < 0.0f || qx >= static_cast<float>(field.nx) || qy >= static_cast<float>(field.ny) ||
    qz >= static_cast<float>(field.nz)) {
    return invalidEsdfQueryResult(static_cast<std::uint8_t>(EsdfQueryOutside), field.field_version);
  }

  const int containing_x = static_cast<int>(std::floor(qx));
  const int containing_y = static_cast<int>(std::floor(qy));
  const int containing_z = static_cast<int>(std::floor(qz));
  const std::size_t containing_index = indexOf(field, containing_x, containing_y, containing_z);
  const float local_x = qx - 0.5f;
  const float local_y = qy - 0.5f;
  const float local_z = qz - 0.5f;
  if (
    local_x < 0.0f || local_y < 0.0f || local_z < 0.0f ||
    local_x >= static_cast<float>(field.nx - 1) || local_y >= static_cast<float>(field.ny - 1) ||
    local_z >= static_cast<float>(field.nz - 1)) {
    EsdfQueryResult result =
      invalidEsdfQueryResult(static_cast<std::uint8_t>(EsdfQueryBoundary), field.field_version);
    result.containing_voxel_flags = generation_->flags(containing_index);
    return result;
  }

  const int base_x = static_cast<int>(std::floor(local_x));
  const int base_y = static_cast<int>(std::floor(local_y));
  const int base_z = static_cast<int>(std::floor(local_z));
  const float fx = local_x - static_cast<float>(base_x);
  const float fy = local_y - static_cast<float>(base_y);
  const float fz = local_z - static_cast<float>(base_z);
  float values[2][2][2];
  std::uint8_t stencil_flags = 0u;
  std::uint8_t status = static_cast<std::uint8_t>(EsdfQueryValid);
  for (int dz = 0; dz < 2; ++dz) {
    for (int dy = 0; dy < 2; ++dy) {
      for (int dx = 0; dx < 2; ++dx) {
        const std::size_t index = indexOf(field, base_x + dx, base_y + dy, base_z + dz);
        const std::uint8_t flags = generation_->flags(index);
        const float value = generation_->esdf(index);
        stencil_flags = static_cast<std::uint8_t>(stencil_flags | flags);
        values[dx][dy][dz] = value;
        if (
          VoxelFlags::has(flags, VoxelFlags::Unseen) ||
          !VoxelFlags::has(flags, VoxelFlags::Observed)) {
          status = static_cast<std::uint8_t>(status | EsdfQueryUnknown);
        }
        if (VoxelFlags::has(flags, VoxelFlags::RobotMask)) {
          status = static_cast<std::uint8_t>(status | EsdfQueryMasked);
        }
        if (VoxelFlags::has(flags, VoxelFlags::Invalid) || !std::isfinite(value)) {
          status = static_cast<std::uint8_t>(status | EsdfQueryInvalid);
        }
      }
    }
  }
  const std::uint8_t rejecting = static_cast<std::uint8_t>(EsdfQueryUnknown | EsdfQueryInvalid);
  if ((status & rejecting) != 0u) {
    status = static_cast<std::uint8_t>(status & ~EsdfQueryValid);
    EsdfQueryResult result = invalidEsdfQueryResult(status, field.field_version);
    result.containing_voxel_flags = generation_->flags(containing_index);
    result.stencil_flags = stencil_flags;
    result.base_x = base_x;
    result.base_y = base_y;
    result.base_z = base_z;
    result.base_voxel_index = indexOf(field, base_x, base_y, base_z);
    return result;
  }

  const float wx0 = 1.0f - fx;
  const float wy0 = 1.0f - fy;
  const float wz0 = 1.0f - fz;
  const float wx1 = fx;
  const float wy1 = fy;
  const float wz1 = fz;
  const float distance = values[0][0][0] * wx0 * wy0 * wz0 + values[1][0][0] * wx1 * wy0 * wz0 +
                         values[0][1][0] * wx0 * wy1 * wz0 + values[1][1][0] * wx1 * wy1 * wz0 +
                         values[0][0][1] * wx0 * wy0 * wz1 + values[1][0][1] * wx1 * wy0 * wz1 +
                         values[0][1][1] * wx0 * wy1 * wz1 + values[1][1][1] * wx1 * wy1 * wz1;
  const float dx = ((values[1][0][0] - values[0][0][0]) * wy0 * wz0 +
                    (values[1][1][0] - values[0][1][0]) * wy1 * wz0 +
                    (values[1][0][1] - values[0][0][1]) * wy0 * wz1 +
                    (values[1][1][1] - values[0][1][1]) * wy1 * wz1) *
                   inv_voxel_size;
  const float dy = ((values[0][1][0] - values[0][0][0]) * wx0 * wz0 +
                    (values[1][1][0] - values[1][0][0]) * wx1 * wz0 +
                    (values[0][1][1] - values[0][0][1]) * wx0 * wz1 +
                    (values[1][1][1] - values[1][0][1]) * wx1 * wz1) *
                   inv_voxel_size;
  const float dz = ((values[0][0][1] - values[0][0][0]) * wx0 * wy0 +
                    (values[1][0][1] - values[1][0][0]) * wx1 * wy0 +
                    (values[0][1][1] - values[0][1][0]) * wx0 * wy1 +
                    (values[1][1][1] - values[1][1][0]) * wx1 * wy1) *
                   inv_voxel_size;
  if (!std::isfinite(distance) || !std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(dz)) {
    EsdfQueryResult result = invalidEsdfQueryResult(
      static_cast<std::uint8_t>(EsdfQueryInvalidGradient), field.field_version);
    result.containing_voxel_flags = generation_->flags(containing_index);
    result.stencil_flags = stencil_flags;
    result.base_x = base_x;
    result.base_y = base_y;
    result.base_z = base_z;
    result.base_voxel_index = indexOf(field, base_x, base_y, base_z);
    return result;
  }

  EsdfQueryResult result = {
    distance, {dx, dy, dz}, status, generation_->flags(containing_index),   stencil_flags,
    base_x,   base_y,       base_z, indexOf(field, base_x, base_y, base_z), field.field_version};
  return result;
}

void EsdfFieldQuery::queryBatch(
  const Vec3f * points_m, std::size_t count, EsdfQueryResult * results) const
{
  if (count != 0u && (points_m == NULL || results == NULL)) {
    throw std::invalid_argument("null ESDF batch query buffer");
  }
  for (std::size_t index = 0u; index < count; ++index) {
    results[index] = query(points_m[index]);
  }
}

}  // namespace tsdf_esdf
