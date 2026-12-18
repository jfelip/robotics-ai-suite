// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <cmath>
#include <cstring>
#include <limits>
#include <tsdf_esdf/esdf/esdf_query_reference.hpp>
#include <tsdf_esdf/field/voxel_flags.hpp>

namespace tsdf_esdf
{
namespace
{

std::uint64_t mix(std::uint64_t hash, std::uint64_t value)
{
  hash ^= value;
  hash *= 1099511628211ull;
  return hash;
}

std::uint64_t computeGridVersion(const Grid & grid)
{
  std::uint64_t hash = 1469598103934665603ull;
  hash = mix(hash, static_cast<std::uint64_t>(grid.nx()));
  hash = mix(hash, static_cast<std::uint64_t>(grid.ny()));
  hash = mix(hash, static_cast<std::uint64_t>(grid.nz()));
  std::uint32_t voxel_size_bits = 0u;
  const float voxel_size = grid.voxelSize();
  std::memcpy(&voxel_size_bits, &voxel_size, sizeof(voxel_size_bits));
  hash = mix(hash, static_cast<std::uint64_t>(voxel_size_bits));
  for (int component = 0; component < 3; ++component) {
    const float origin_component = grid.origin()[component];
    std::uint32_t origin_bits = 0u;
    std::memcpy(&origin_bits, &origin_component, sizeof(origin_bits));
    hash = mix(hash, static_cast<std::uint64_t>(origin_bits));
  }
  return hash;
}

EsdfSample invalidSample(std::uint8_t status, std::uint64_t version)
{
  EsdfSample sample = {
    std::numeric_limits<float>::infinity(), Eigen::Vector3f::Zero(), status, version};
  return sample;
}

}  // namespace

EsdfQueryReference::EsdfQueryReference(const EsdfVolume & volume)
: volume_(volume), grid_version_(computeGridVersion(volume.grid()))
{
}

EsdfSample EsdfQueryReference::query(const Eigen::Vector3f & point_m) const
{
  const Grid & volume_grid = volume_.grid();
  const Eigen::Vector3f local =
    (point_m - volume_grid.origin()) / volume_grid.voxelSize() - Eigen::Vector3f::Constant(0.5f);
  const Eigen::Vector3f upper(
    static_cast<float>(volume_grid.nx() - 1), static_cast<float>(volume_grid.ny() - 1),
    static_cast<float>(volume_grid.nz() - 1));
  if ((local.array() < 0.0f).any() || (local.array() >= upper.array()).any()) {
    return invalidSample(static_cast<std::uint8_t>(EsdfSampleOutside), grid_version_);
  }

  const Eigen::Vector3i base = local.array().floor().cast<int>();
  const Eigen::Vector3f fraction = local - base.cast<float>();
  float values[2][2][2];
  std::uint8_t status = static_cast<std::uint8_t>(EsdfSampleValid);
  for (int dz = 0; dz < 2; ++dz) {
    for (int dy = 0; dy < 2; ++dy) {
      for (int dx = 0; dx < 2; ++dx) {
        const int x = base.x() + dx;
        const int y = base.y() + dy;
        const int z = base.z() + dz;
        const std::size_t index = volume_grid.index(x, y, z);
        const std::uint8_t flags = volume_.flags(index);
        if (
          VoxelFlags::has(flags, VoxelFlags::Unseen) ||
          VoxelFlags::has(flags, VoxelFlags::Invalid) || !std::isfinite(volume_.esdf(index))) {
          status = static_cast<std::uint8_t>(
            (status & ~static_cast<std::uint8_t>(EsdfSampleValid)) |
            static_cast<std::uint8_t>(EsdfSampleUnseen));
        }
        if (VoxelFlags::has(flags, VoxelFlags::RobotMask)) {
          status = static_cast<std::uint8_t>(
            (status & ~static_cast<std::uint8_t>(EsdfSampleValid)) |
            static_cast<std::uint8_t>(EsdfSampleMasked));
        }
        values[dx][dy][dz] = volume_.esdf(index);
      }
    }
  }
  if (status != static_cast<std::uint8_t>(EsdfSampleValid)) {
    return invalidSample(status, grid_version_);
  }

  const float wx0 = 1.0f - fraction.x();
  const float wy0 = 1.0f - fraction.y();
  const float wz0 = 1.0f - fraction.z();
  const float wx1 = fraction.x();
  const float wy1 = fraction.y();
  const float wz1 = fraction.z();
  const float distance = values[0][0][0] * wx0 * wy0 * wz0 + values[1][0][0] * wx1 * wy0 * wz0 +
                         values[0][1][0] * wx0 * wy1 * wz0 + values[1][1][0] * wx1 * wy1 * wz0 +
                         values[0][0][1] * wx0 * wy0 * wz1 + values[1][0][1] * wx1 * wy0 * wz1 +
                         values[0][1][1] * wx0 * wy1 * wz1 + values[1][1][1] * wx1 * wy1 * wz1;
  const float dx = ((values[1][0][0] - values[0][0][0]) * wy0 * wz0 +
                    (values[1][1][0] - values[0][1][0]) * wy1 * wz0 +
                    (values[1][0][1] - values[0][0][1]) * wy0 * wz1 +
                    (values[1][1][1] - values[0][1][1]) * wy1 * wz1) /
                   volume_grid.voxelSize();
  const float dy = ((values[0][1][0] - values[0][0][0]) * wx0 * wz0 +
                    (values[1][1][0] - values[1][0][0]) * wx1 * wz0 +
                    (values[0][1][1] - values[0][0][1]) * wx0 * wz1 +
                    (values[1][1][1] - values[1][0][1]) * wx1 * wz1) /
                   volume_grid.voxelSize();
  const float dz = ((values[0][0][1] - values[0][0][0]) * wx0 * wy0 +
                    (values[1][0][1] - values[1][0][0]) * wx1 * wy0 +
                    (values[0][1][1] - values[0][1][0]) * wx0 * wy1 +
                    (values[1][1][1] - values[1][1][0]) * wx1 * wy1) /
                   volume_grid.voxelSize();
  if (!std::isfinite(distance) || !std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(dz)) {
    return invalidSample(static_cast<std::uint8_t>(EsdfSampleInvalidGradient), grid_version_);
  }
  EsdfSample sample = {distance, Eigen::Vector3f(dx, dy, dz), status, grid_version_};
  return sample;
}

}  // namespace tsdf_esdf
