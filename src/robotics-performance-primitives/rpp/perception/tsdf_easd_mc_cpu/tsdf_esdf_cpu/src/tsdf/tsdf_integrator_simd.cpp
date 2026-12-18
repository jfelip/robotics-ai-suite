// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <tsdf_esdf/field/voxel_flags.hpp>
#include <tsdf_esdf/tsdf/tsdf_integrator_simd.hpp>

#if defined(TSDF_ESDF_USE_AVX2)
#include <immintrin.h>
#elif defined(TSDF_ESDF_USE_SSE2)
#include <emmintrin.h>
#endif

namespace tsdf_esdf
{
namespace
{

bool sameGrid(const Grid & left, const Grid & right)
{
  const Eigen::Vector3f delta = left.origin() - right.origin();
  return left.nx() == right.nx() && left.ny() == right.ny() && left.nz() == right.nz() &&
         left.frameId() == right.frameId() &&
         std::fabs(left.voxelSize() - right.voxelSize()) <= 1e-7f && delta.squaredNorm() <= 1e-14f;
}

void updateScalar(
  const DepthImage & depth, const TsdfCameraCache & cache, float truncation_distance_m,
  std::uint16_t maximum_weight, std::size_t index, TsdfVolume * volume,
  TsdfIntegrationStats * stats)
{
  if (!cache.projected(index)) {
    return;
  }
  if (VoxelFlags::has(volume->flags(index), VoxelFlags::RobotMask)) {
    return;
  }
  ++stats->projected_voxels;
  const int u = cache.pixelU(index);
  const int v = cache.pixelV(index);
  if (!depth.valid(u, v)) {
    return;
  }
  ++stats->valid_depth_samples;
  const float signed_distance_m = depth.depthMeters(u, v) - cache.voxelDepth(index);
  if (signed_distance_m < -truncation_distance_m) {
    return;
  }
  const float sample = std::max(-1.0f, std::min(1.0f, signed_distance_m / truncation_distance_m));
  const std::uint16_t old_weight = volume->weight(index);
  const std::uint16_t new_weight =
    old_weight < maximum_weight ? static_cast<std::uint16_t>(old_weight + 1u) : maximum_weight;
  const float old_contribution =
    old_weight == 0u ? 0.0f : static_cast<float>(new_weight - 1u) * volume->tsdf(index);
  volume->tsdfData()[index] = (old_contribution + sample) / static_cast<float>(new_weight);
  volume->weightData()[index] = new_weight;
  volume->flagsData()[index] = VoxelFlags::Observed;
  ++stats->updated_voxels;
}

#if defined(TSDF_ESDF_USE_AVX2)
void updateEightValid(
  const DepthImage & depth, const TsdfCameraCache & cache, float truncation_distance_m,
  std::uint16_t maximum_weight, std::size_t first, TsdfVolume * volume,
  TsdfIntegrationStats * stats)
{
  alignas(32) float depth_values[8];
  alignas(32) float voxel_depths[8];
  alignas(32) float old_tsdf[8];
  alignas(32) float samples[8];
  for (int lane = 0; lane < 8; ++lane) {
    const std::size_t index = first + static_cast<std::size_t>(lane);
    depth_values[lane] =
      static_cast<float>(depth.data()[cache.depthOffset(index)]) * depth.depthScale();
    voxel_depths[lane] = cache.voxelDepth(index);
    old_tsdf[lane] = volume->tsdf(index);
  }
  const __m256 sample = _mm256_div_ps(
    _mm256_sub_ps(_mm256_load_ps(depth_values), _mm256_load_ps(voxel_depths)),
    _mm256_set1_ps(truncation_distance_m));
  const __m256 clamped =
    _mm256_max_ps(_mm256_set1_ps(-1.0f), _mm256_min_ps(_mm256_set1_ps(1.0f), sample));
  _mm256_store_ps(samples, clamped);
  for (int lane = 0; lane < 8; ++lane) {
    const std::size_t index = first + static_cast<std::size_t>(lane);
    const std::uint16_t old_weight = volume->weight(index);
    const std::uint16_t new_weight =
      old_weight < maximum_weight ? static_cast<std::uint16_t>(old_weight + 1u) : maximum_weight;
    const float old_contribution =
      old_weight == 0u ? 0.0f : static_cast<float>(new_weight - 1u) * old_tsdf[lane];
    volume->tsdfData()[index] = (old_contribution + samples[lane]) / static_cast<float>(new_weight);
    volume->weightData()[index] = new_weight;
    volume->flagsData()[index] = VoxelFlags::Observed;
  }
  stats->projected_voxels += 8u;
  stats->valid_depth_samples += 8u;
  stats->updated_voxels += 8u;
}
#elif defined(TSDF_ESDF_USE_SSE2)
void updateFourValid(
  const DepthImage & depth, const TsdfCameraCache & cache, float truncation_distance_m,
  std::uint16_t maximum_weight, std::size_t first, TsdfVolume * volume,
  TsdfIntegrationStats * stats)
{
  alignas(16) float depth_values[4];
  alignas(16) float voxel_depths[4];
  alignas(16) float old_tsdf[4];
  alignas(16) float samples[4];
  for (int lane = 0; lane < 4; ++lane) {
    const std::size_t index = first + static_cast<std::size_t>(lane);
    depth_values[lane] =
      static_cast<float>(depth.data()[cache.depthOffset(index)]) * depth.depthScale();
    voxel_depths[lane] = cache.voxelDepth(index);
    old_tsdf[lane] = volume->tsdf(index);
  }
  const __m128 sample = _mm_div_ps(
    _mm_sub_ps(_mm_load_ps(depth_values), _mm_load_ps(voxel_depths)),
    _mm_set1_ps(truncation_distance_m));
  const __m128 clamped = _mm_max_ps(_mm_set1_ps(-1.0f), _mm_min_ps(_mm_set1_ps(1.0f), sample));
  _mm_store_ps(samples, clamped);
  for (int lane = 0; lane < 4; ++lane) {
    const std::size_t index = first + static_cast<std::size_t>(lane);
    const std::uint16_t old_weight = volume->weight(index);
    const std::uint16_t new_weight =
      old_weight < maximum_weight ? static_cast<std::uint16_t>(old_weight + 1u) : maximum_weight;
    const float old_contribution =
      old_weight == 0u ? 0.0f : static_cast<float>(new_weight - 1u) * old_tsdf[lane];
    volume->tsdfData()[index] = (old_contribution + samples[lane]) / static_cast<float>(new_weight);
    volume->weightData()[index] = new_weight;
    volume->flagsData()[index] = VoxelFlags::Observed;
  }
  stats->projected_voxels += 4u;
  stats->valid_depth_samples += 4u;
  stats->updated_voxels += 4u;
}
#endif

}  // namespace

TsdfIntegratorSimd::TsdfIntegratorSimd(float truncation_distance_m, std::uint16_t maximum_weight)
: truncation_distance_m_(truncation_distance_m), maximum_weight_(maximum_weight)
{
  if (
    !std::isfinite(truncation_distance_m) || !(truncation_distance_m > 0.0f) ||
    maximum_weight == 0u) {
    throw std::invalid_argument("Invalid TSDF truncation distance or maximum weight");
  }
}

TsdfIntegrationStats TsdfIntegratorSimd::integrate(
  const DepthImage & depth, const TsdfCameraCache & cache, TsdfVolume * volume) const
{
  if (volume == NULL) {
    throw std::invalid_argument("TSDF volume must not be null");
  }
  if (depth.width() <= 0 || depth.height() <= 0) {
    throw std::invalid_argument("Depth image dimensions must be positive");
  }
  if (!sameGrid(cache.grid(), volume->grid())) {
    throw std::invalid_argument("Cached grid and TSDF grid must match");
  }
  if (depth.width() != cache.cameraWidth() || depth.height() != cache.cameraHeight()) {
    throw std::invalid_argument("Depth image dimensions do not match cache");
  }
  if (!cache.matchesDepth(depth)) {
    throw std::invalid_argument("Depth format does not match cache contract");
  }

  TsdfIntegrationStats stats;
  if (cache.maxX() < cache.minX() || cache.maxY() < cache.minY() || cache.maxZ() < cache.minZ()) {
    return stats;
  }
  for (int z = cache.minZ(); z <= cache.maxZ(); ++z) {
    for (int y = cache.minY(); y <= cache.maxY(); ++y) {
      int x = cache.minX();
#if defined(TSDF_ESDF_USE_AVX2)
      for (; x + 7 <= cache.maxX(); x += 8) {
        const std::size_t first = cache.grid().index(x, y, z);
        bool all_projected_and_valid = true;
        for (int lane = 0; lane < 8; ++lane) {
          const std::size_t index = first + static_cast<std::size_t>(lane);
          if (
            !cache.projected(index) || !depth.valid(cache.pixelU(index), cache.pixelV(index)) ||
            depth.depthMeters(cache.pixelU(index), cache.pixelV(index)) - cache.voxelDepth(index) <
              -truncation_distance_m_ ||
            VoxelFlags::has(volume->flags(index), VoxelFlags::RobotMask)) {
            all_projected_and_valid = false;
            break;
          }
        }
        if (all_projected_and_valid) {
          updateEightValid(
            depth, cache, truncation_distance_m_, maximum_weight_, first, volume, &stats);
          continue;
        }
        for (int lane = 0; lane < 8; ++lane) {
          updateScalar(
            depth, cache, truncation_distance_m_, maximum_weight_,
            first + static_cast<std::size_t>(lane), volume, &stats);
        }
      }
#elif defined(TSDF_ESDF_USE_SSE2)
      for (; x + 3 <= cache.maxX(); x += 4) {
        const std::size_t first = cache.grid().index(x, y, z);
        bool all_projected_and_valid = true;
        for (int lane = 0; lane < 4; ++lane) {
          const std::size_t index = first + static_cast<std::size_t>(lane);
          if (
            !cache.projected(index) || !depth.valid(cache.pixelU(index), cache.pixelV(index)) ||
            depth.depthMeters(cache.pixelU(index), cache.pixelV(index)) - cache.voxelDepth(index) <
              -truncation_distance_m_ ||
            VoxelFlags::has(volume->flags(index), VoxelFlags::RobotMask)) {
            all_projected_and_valid = false;
            break;
          }
        }
        if (all_projected_and_valid) {
          updateFourValid(
            depth, cache, truncation_distance_m_, maximum_weight_, first, volume, &stats);
          continue;
        }
        for (int lane = 0; lane < 4; ++lane) {
          updateScalar(
            depth, cache, truncation_distance_m_, maximum_weight_,
            first + static_cast<std::size_t>(lane), volume, &stats);
        }
      }
#endif
      for (; x <= cache.maxX(); ++x) {
        updateScalar(
          depth, cache, truncation_distance_m_, maximum_weight_, cache.grid().index(x, y, z),
          volume, &stats);
      }
    }
  }
  return stats;
}

TsdfIntegrationStats TsdfIntegratorSimd::integrate(
  const DepthImage & depth, const CameraModel & camera, const TsdfCameraCache & cache,
  TsdfVolume * volume) const
{
  if (volume == NULL || !cache.matches(volume->grid(), camera, depth)) {
    throw std::invalid_argument("Cached projection metadata does not match input");
  }
  return integrate(depth, cache, volume);
}

}  // namespace tsdf_esdf
