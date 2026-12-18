// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_TSDF_TSDF_MULTIVIEW_FUSION_HPP
#define TSDF_ESDF_TSDF_TSDF_MULTIVIEW_FUSION_HPP

#include <cstddef>
#include <cstdint>
#include <tsdf_esdf/field/tsdf_volume.hpp>
#include <tsdf_esdf/input/camera_model.hpp>
#include <tsdf_esdf/input/depth_image.hpp>
#include <tsdf_esdf/input/depth_image_view.hpp>
#include <tsdf_esdf/tsdf/tsdf_integrator_cached.hpp>
#include <tsdf_esdf/tsdf/tsdf_integrator_reference.hpp>
#include <vector>

namespace tsdf_esdf
{

struct TsdfMultiViewPolicy
{
  std::size_t minimum_camera_support;
  bool require_sign_consistency;

  TsdfMultiViewPolicy() : minimum_camera_support(2u), require_sign_consistency(true) {}
};

struct TsdfMultiViewStats
{
  TsdfIntegrationStats integration;
  std::size_t confirmed_voxels;
  std::size_t rejected_voxels;
  std::size_t sign_conflict_voxels;
  std::size_t support_mask_bytes;
  std::size_t sign_mask_bytes;

  TsdfMultiViewStats()
  : integration(),
    confirmed_voxels(0u),
    rejected_voxels(0u),
    sign_conflict_voxels(0u),
    support_mask_bytes(0u),
    sign_mask_bytes(0u)
  {
  }
};

// Fuses one synchronized four-camera capture without losing camera evidence.
// The raw volume is optional diagnostic evidence. The confirmed volume is the
// only
// volume intended as input to a safety ESDF: unsupported or contradictory
// voxels remain unseen rather than being declared free.
class TsdfMultiViewFusion
{
public:
  TsdfMultiViewFusion(
    float truncation_distance_m, const TsdfMultiViewPolicy & policy = TsdfMultiViewPolicy(),
    std::uint16_t maximum_weight = 65535u);

  TsdfMultiViewStats integrateSnapshot(
    const std::vector<DepthImage> & depths, const std::vector<CameraModel> & cameras,
    TsdfVolume * raw_volume, TsdfVolume * confirmed_volume);

  TsdfMultiViewStats integrateSnapshotCached(
    const std::vector<DepthImage> & depths, const std::vector<CameraModel> & cameras,
    const std::vector<TsdfCameraCache, Eigen::aligned_allocator<TsdfCameraCache>> & caches,
    TsdfVolume * raw_volume, TsdfVolume * confirmed_volume);

  TsdfMultiViewStats integrateSnapshotCached(
    const std::vector<ConstDepthImageView> & depths, const std::vector<CameraModel> & cameras,
    const std::vector<TsdfCameraCache, Eigen::aligned_allocator<TsdfCameraCache>> & caches,
    TsdfVolume * raw_volume, TsdfVolume * confirmed_volume);

  std::uint8_t cameraSupport(std::size_t index) const;
  std::uint8_t negativeSupport(std::size_t index) const;
  std::uint8_t positiveSupport(std::size_t index) const;
  std::size_t memoryBytes(std::size_t voxel_count) const;

private:
  TsdfMultiViewStats integrateSnapshotImpl(
    const std::vector<DepthImage> & depths, const std::vector<CameraModel> & cameras,
    const std::vector<TsdfCameraCache, Eigen::aligned_allocator<TsdfCameraCache>> * caches,
    TsdfVolume * raw_volume, TsdfVolume * confirmed_volume);
  TsdfMultiViewStats integrateSnapshotViewImpl(
    const std::vector<ConstDepthImageView> & depths, const std::vector<CameraModel> & cameras,
    const std::vector<TsdfCameraCache, Eigen::aligned_allocator<TsdfCameraCache>> * caches,
    TsdfVolume * raw_volume, TsdfVolume * confirmed_volume);
  float truncation_distance_m_;
  std::uint16_t maximum_weight_;
  TsdfMultiViewPolicy policy_;
  std::vector<std::uint8_t> camera_support_;
  std::vector<std::uint8_t> negative_support_;
  std::vector<std::uint8_t> positive_support_;
};

}  // namespace tsdf_esdf

#endif
