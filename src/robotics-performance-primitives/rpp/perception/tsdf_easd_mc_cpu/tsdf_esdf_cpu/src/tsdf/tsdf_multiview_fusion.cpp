// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <memory>
#include <stdexcept>
#include <tsdf_esdf/field/voxel_flags.hpp>
#include <tsdf_esdf/tsdf/tsdf_multiview_fusion.hpp>

namespace tsdf_esdf
{

TsdfMultiViewFusion::TsdfMultiViewFusion(
  float truncation_distance_m, const TsdfMultiViewPolicy & policy, std::uint16_t maximum_weight)
: truncation_distance_m_(truncation_distance_m), maximum_weight_(maximum_weight), policy_(policy)
{
  if (policy_.minimum_camera_support == 0u || policy_.minimum_camera_support > 4u) {
    throw std::invalid_argument("camera support must be in the range 1..4");
  }
}

TsdfMultiViewStats TsdfMultiViewFusion::integrateSnapshot(
  const std::vector<DepthImage> & depths, const std::vector<CameraModel> & cameras,
  TsdfVolume * raw_volume, TsdfVolume * confirmed_volume)
{
  return integrateSnapshotImpl(depths, cameras, NULL, raw_volume, confirmed_volume);
}

TsdfMultiViewStats TsdfMultiViewFusion::integrateSnapshotCached(
  const std::vector<DepthImage> & depths, const std::vector<CameraModel> & cameras,
  const std::vector<TsdfCameraCache, Eigen::aligned_allocator<TsdfCameraCache>> & caches,
  TsdfVolume * raw_volume, TsdfVolume * confirmed_volume)
{
  if (
    caches.empty() || caches.size() > 4u || caches.size() != depths.size() ||
    caches.size() != cameras.size()) {
    throw std::invalid_argument("cached multi-view capture must contain 1..4 matching caches");
  }
  return integrateSnapshotImpl(depths, cameras, &caches, raw_volume, confirmed_volume);
}

TsdfMultiViewStats TsdfMultiViewFusion::integrateSnapshotCached(
  const std::vector<ConstDepthImageView> & depths, const std::vector<CameraModel> & cameras,
  const std::vector<TsdfCameraCache, Eigen::aligned_allocator<TsdfCameraCache>> & caches,
  TsdfVolume * raw_volume, TsdfVolume * confirmed_volume)
{
  if (
    caches.empty() || caches.size() > 4u || caches.size() != depths.size() ||
    caches.size() != cameras.size()) {
    throw std::invalid_argument("cached multi-view capture must contain 1..4 matching caches");
  }
  return integrateSnapshotViewImpl(depths, cameras, &caches, raw_volume, confirmed_volume);
}

TsdfMultiViewStats TsdfMultiViewFusion::integrateSnapshotImpl(
  const std::vector<DepthImage> & depths, const std::vector<CameraModel> & cameras,
  const std::vector<TsdfCameraCache, Eigen::aligned_allocator<TsdfCameraCache>> * caches,
  TsdfVolume * raw_volume, TsdfVolume * confirmed_volume)
{
  if (confirmed_volume == NULL) {
    throw std::invalid_argument("confirmed multi-view volume must not be null");
  }
  if (depths.empty() || depths.size() > 4u || depths.size() != cameras.size()) {
    throw std::invalid_argument("multi-view capture must contain 1..4 matching views");
  }
  if (
    raw_volume != NULL &&
    raw_volume->grid().voxelCount() != confirmed_volume->grid().voxelCount()) {
    throw std::invalid_argument("multi-view output grids must match");
  }
  const Grid & grid = confirmed_volume->grid();
  if (
    (raw_volume != NULL && grid.frameId() != raw_volume->grid().frameId()) ||
    grid.frameId() != confirmed_volume->grid().frameId() ||
    grid.nx() != confirmed_volume->grid().nx() || grid.ny() != confirmed_volume->grid().ny() ||
    grid.nz() != confirmed_volume->grid().nz() ||
    (raw_volume != NULL &&
     (grid.nx() != raw_volume->grid().nx() || grid.ny() != raw_volume->grid().ny() ||
      grid.nz() != raw_volume->grid().nz()))) {
    throw std::invalid_argument("multi-view output grids must match");
  }

  camera_support_.assign(grid.voxelCount(), 0u);
  negative_support_.assign(grid.voxelCount(), 0u);
  positive_support_.assign(grid.voxelCount(), 0u);
  if (raw_volume != NULL) raw_volume->reset();
  confirmed_volume->reset();

  std::vector<std::unique_ptr<TsdfVolume>> contributions;
  contributions.reserve(cameras.size());
  TsdfMultiViewStats stats;
  const TsdfIntegratorReference integrator(truncation_distance_m_, maximum_weight_);
  for (std::size_t camera_index = 0u; camera_index < cameras.size(); ++camera_index) {
    contributions.emplace_back(new TsdfVolume(grid));
    TsdfIntegrationStats one;
    if (caches == NULL) {
      one = integrator.integrate(
        depths[camera_index], cameras[camera_index], contributions.back().get());
    } else {
      const TsdfIntegratorCached cached_integrator(truncation_distance_m_, maximum_weight_);
      one = cached_integrator.integrate(
        depths[camera_index], cameras[camera_index], caches->at(camera_index),
        contributions.back().get());
    }
    stats.integration.projected_voxels += one.projected_voxels;
    stats.integration.valid_depth_samples += one.valid_depth_samples;
    stats.integration.updated_voxels += one.updated_voxels;
    const std::uint8_t camera_bit = static_cast<std::uint8_t>(1u << camera_index);
    for (std::size_t index = 0u; index < grid.voxelCount(); ++index) {
      if (contributions.back()->weight(index) == 0u) continue;
      camera_support_[index] = static_cast<std::uint8_t>(camera_support_[index] | camera_bit);
      if (contributions.back()->tsdf(index) < 0.0f) {
        negative_support_[index] = static_cast<std::uint8_t>(negative_support_[index] | camera_bit);
      } else {
        positive_support_[index] = static_cast<std::uint8_t>(positive_support_[index] | camera_bit);
      }
    }
  }

  for (std::size_t index = 0u; index < grid.voxelCount(); ++index) {
    std::size_t support = 0u;
    std::size_t negative = 0u;
    std::size_t positive = 0u;
    double raw_sum = 0.0;
    std::size_t raw_weight = 0u;
    for (const std::unique_ptr<TsdfVolume> & contribution : contributions) {
      const std::uint16_t weight = contribution->weight(index);
      if (weight == 0u) continue;
      ++support;
      if (contribution->tsdf(index) < 0.0f)
        ++negative;
      else
        ++positive;
      raw_sum += static_cast<double>(contribution->tsdf(index)) * static_cast<double>(weight);
      raw_weight += weight;
    }
    if (raw_volume != NULL && raw_weight != 0u) {
      raw_volume->tsdfData()[index] = static_cast<float>(raw_sum / static_cast<double>(raw_weight));
      raw_volume->weightData()[index] =
        static_cast<std::uint16_t>(std::min<std::size_t>(raw_weight, maximum_weight_));
      raw_volume->flagsData()[index] = VoxelFlags::Observed;
    }
    // Opposite signs are expected near a real surface. Only a tie is
    // ambiguous; a strict majority supplies the conservative sign decision.
    const bool sign_conflict = negative == positive && negative != 0u;
    const bool enough_support = support >= policy_.minimum_camera_support;
    const bool has_consistent_sign = !policy_.require_sign_consistency || !sign_conflict;
    if (!enough_support || !has_consistent_sign) {
      ++stats.rejected_voxels;
      if (sign_conflict) ++stats.sign_conflict_voxels;
      continue;
    }
    const bool majority_negative = negative >= positive;
    double confirmed_sum = 0.0;
    std::size_t confirmed_weight = 0u;
    for (const std::unique_ptr<TsdfVolume> & contribution : contributions) {
      const std::uint16_t weight = contribution->weight(index);
      if (weight == 0u) continue;
      if (
        policy_.require_sign_consistency &&
        ((contribution->tsdf(index) < 0.0f) != majority_negative))
        continue;
      confirmed_sum += static_cast<double>(contribution->tsdf(index)) * static_cast<double>(weight);
      confirmed_weight += weight;
    }
    if (confirmed_weight == 0u) {
      ++stats.rejected_voxels;
      continue;
    }
    confirmed_volume->tsdfData()[index] =
      static_cast<float>(confirmed_sum / static_cast<double>(confirmed_weight));
    confirmed_volume->weightData()[index] =
      static_cast<std::uint16_t>(std::min<std::size_t>(confirmed_weight, maximum_weight_));
    confirmed_volume->flagsData()[index] = VoxelFlags::Observed;
    ++stats.confirmed_voxels;
  }
  stats.support_mask_bytes = camera_support_.size();
  stats.sign_mask_bytes = negative_support_.size() + positive_support_.size();
  return stats;
}

TsdfMultiViewStats TsdfMultiViewFusion::integrateSnapshotViewImpl(
  const std::vector<ConstDepthImageView> & depths, const std::vector<CameraModel> & cameras,
  const std::vector<TsdfCameraCache, Eigen::aligned_allocator<TsdfCameraCache>> * caches,
  TsdfVolume * raw_volume, TsdfVolume * confirmed_volume)
{
  if (
    confirmed_volume == NULL || caches == NULL || depths.empty() || depths.size() > 4u ||
    depths.size() != cameras.size() || depths.size() != caches->size()) {
    throw std::invalid_argument("invalid cached multi-view depth views");
  }
  const Grid & grid = confirmed_volume->grid();
  if (raw_volume != NULL && raw_volume->grid().voxelCount() != grid.voxelCount()) {
    throw std::invalid_argument("multi-view output grids must match");
  }
  camera_support_.assign(grid.voxelCount(), 0u);
  negative_support_.assign(grid.voxelCount(), 0u);
  positive_support_.assign(grid.voxelCount(), 0u);
  if (raw_volume != NULL) raw_volume->reset();
  confirmed_volume->reset();

  std::vector<std::unique_ptr<TsdfVolume>> contributions;
  contributions.reserve(cameras.size());
  TsdfMultiViewStats stats;
  const TsdfIntegratorCached integrator(truncation_distance_m_, maximum_weight_);
  for (std::size_t camera_index = 0u; camera_index < cameras.size(); ++camera_index) {
    if (!caches->at(camera_index).matches(grid, cameras[camera_index], depths[camera_index])) {
      throw std::invalid_argument("Cached projection metadata does not match input");
    }
    contributions.emplace_back(new TsdfVolume(grid));
    const TsdfIntegrationStats one = integrator.integrate(
      depths[camera_index], caches->at(camera_index), contributions.back().get());
    stats.integration.projected_voxels += one.projected_voxels;
    stats.integration.valid_depth_samples += one.valid_depth_samples;
    stats.integration.updated_voxels += one.updated_voxels;
    const std::uint8_t camera_bit = static_cast<std::uint8_t>(1u << camera_index);
    for (std::size_t index = 0u; index < grid.voxelCount(); ++index) {
      if (contributions.back()->weight(index) == 0u) continue;
      camera_support_[index] = static_cast<std::uint8_t>(camera_support_[index] | camera_bit);
      if (contributions.back()->tsdf(index) < 0.0f)
        negative_support_[index] = static_cast<std::uint8_t>(negative_support_[index] | camera_bit);
      else
        positive_support_[index] = static_cast<std::uint8_t>(positive_support_[index] | camera_bit);
    }
  }

  for (std::size_t index = 0u; index < grid.voxelCount(); ++index) {
    std::size_t support = 0u, negative = 0u, positive = 0u;
    double raw_sum = 0.0;
    std::size_t raw_weight = 0u;
    for (const std::unique_ptr<TsdfVolume> & contribution : contributions) {
      const std::uint16_t weight = contribution->weight(index);
      if (weight == 0u) continue;
      ++support;
      if (contribution->tsdf(index) < 0.0f)
        ++negative;
      else
        ++positive;
      raw_sum += static_cast<double>(contribution->tsdf(index)) * weight;
      raw_weight += weight;
    }
    if (raw_volume != NULL && raw_weight != 0u) {
      raw_volume->tsdfData()[index] = static_cast<float>(raw_sum / static_cast<double>(raw_weight));
      raw_volume->weightData()[index] =
        static_cast<std::uint16_t>(std::min<std::size_t>(raw_weight, maximum_weight_));
      raw_volume->flagsData()[index] = VoxelFlags::Observed;
    }
    const bool sign_conflict = negative == positive && negative != 0u;
    const bool enough_support = support >= policy_.minimum_camera_support;
    if (!enough_support || (policy_.require_sign_consistency && sign_conflict)) {
      ++stats.rejected_voxels;
      if (sign_conflict) ++stats.sign_conflict_voxels;
      continue;
    }
    const bool majority_negative = negative >= positive;
    double confirmed_sum = 0.0;
    std::size_t confirmed_weight = 0u;
    for (const std::unique_ptr<TsdfVolume> & contribution : contributions) {
      const std::uint16_t weight = contribution->weight(index);
      if (weight == 0u) continue;
      if (
        policy_.require_sign_consistency &&
        ((contribution->tsdf(index) < 0.0f) != majority_negative))
        continue;
      confirmed_sum += static_cast<double>(contribution->tsdf(index)) * weight;
      confirmed_weight += weight;
    }
    if (confirmed_weight == 0u) {
      ++stats.rejected_voxels;
      continue;
    }
    confirmed_volume->tsdfData()[index] =
      static_cast<float>(confirmed_sum / static_cast<double>(confirmed_weight));
    confirmed_volume->weightData()[index] =
      static_cast<std::uint16_t>(std::min<std::size_t>(confirmed_weight, maximum_weight_));
    confirmed_volume->flagsData()[index] = VoxelFlags::Observed;
    ++stats.confirmed_voxels;
  }
  stats.support_mask_bytes = camera_support_.size();
  stats.sign_mask_bytes = negative_support_.size() + positive_support_.size();
  return stats;
}

std::uint8_t TsdfMultiViewFusion::cameraSupport(std::size_t index) const
{
  return camera_support_.at(index);
}
std::uint8_t TsdfMultiViewFusion::negativeSupport(std::size_t index) const
{
  return negative_support_.at(index);
}
std::uint8_t TsdfMultiViewFusion::positiveSupport(std::size_t index) const
{
  return positive_support_.at(index);
}

std::size_t TsdfMultiViewFusion::memoryBytes(std::size_t voxel_count) const
{
  return voxel_count * 3u;
}

}  // namespace tsdf_esdf
