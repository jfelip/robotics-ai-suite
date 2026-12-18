// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <Eigen/Geometry>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <string>
#include <tsdf_esdf/esdf/esdf_calculator_euclidean.hpp>
#include <tsdf_esdf/field/tsdf_volume.hpp>
#include <tsdf_esdf/field/voxel_flags.hpp>
#include <tsdf_esdf/geometry/grid.hpp>
#include <tsdf_esdf/input/camera_model.hpp>
#include <tsdf_esdf/input/depth_image.hpp>
#include <tsdf_esdf/input/depth_image_view.hpp>
#include <tsdf_esdf/synthetic/depth_generator.hpp>
#include <tsdf_esdf/synthetic/scene.hpp>
#include <tsdf_esdf/synthetic/sphere.hpp>
#include <tsdf_esdf/tsdf/tsdf_multiview_fusion.hpp>
#include <vector>

int main()
{
  using namespace tsdf_esdf;
  using namespace tsdf_esdf::synthetic;
  const Grid grid(24, 24, 20, 0.04f, Eigen::Vector3f(-0.48f, -0.48f, 0.8f), "base_link");
  SyntheticScene scene;
  scene.addSphere(Sphere(Eigen::Vector3f(0.0f, 0.0f, 1.6f), 0.24f));
  std::vector<CameraModel> cameras;
  std::vector<DepthImage> depths;
  for (int camera_index = 0; camera_index < 4; ++camera_index) {
    Eigen::Isometry3f pose = Eigen::Isometry3f::Identity();
    pose.translation() =
      Eigen::Vector3f(camera_index == 0 ? -0.20f : 0.20f, camera_index < 2 ? -0.20f : 0.20f, 0.0f);
    CameraModel camera(80, 60, 80.0f, 80.0f, 39.5f, 29.5f, Transform(pose));
    camera.setOpticalFrameId("multiview_camera_" + std::to_string(camera_index));
    camera.setBaseFrameId(grid.frameId());
    DepthImage depth = DepthGenerator(camera, scene, 0.001f, 0.1f, 4.0f).generate();
    depth.setFrameId(camera.opticalFrameId());
    cameras.push_back(camera);
    depths.push_back(depth);
  }
  // One closer valid return is deliberately injected in one camera only.
  bool changed = false;
  for (int v = 0; v < depths[0].height() && !changed; ++v) {
    for (int u = 0; u < depths[0].width(); ++u) {
      if (depths[0].valid(u, v)) {
        const std::uint16_t old_depth = depths[0].at(u, v);
        depths[0].set(u, v, static_cast<std::uint16_t>(old_depth > 80u ? old_depth - 80u : 1u));
        changed = true;
        break;
      }
    }
  }
  assert(changed);

  TsdfVolume raw(grid);
  TsdfVolume confirmed(grid);
  TsdfMultiViewPolicy policy;
  TsdfMultiViewFusion fusion(0.12f, policy);
  const TsdfMultiViewStats stats = fusion.integrateSnapshot(depths, cameras, &raw, &confirmed);
  assert(stats.integration.updated_voxels > 0u);
  assert(stats.confirmed_voxels > 0u);
  assert(stats.confirmed_voxels < raw.size());
  assert(stats.rejected_voxels > 0u);
  assert(stats.support_mask_bytes == grid.voxelCount());
  assert(stats.sign_mask_bytes == 2u * grid.voxelCount());

  bool found_single_camera_support = false;
  bool found_multi_camera_support = false;
  for (std::size_t index = 0u; index < raw.size(); ++index) {
    const std::uint8_t support = fusion.cameraSupport(index);
    if (support != 0u && (support & static_cast<std::uint8_t>(support - 1u)) == 0u) {
      found_single_camera_support = true;
    }
    if ((support & static_cast<std::uint8_t>(support - 1u)) != 0u) {
      found_multi_camera_support = true;
    }
    if (confirmed.weight(index) != 0u) {
      assert((support & static_cast<std::uint8_t>(support - 1u)) != 0u);
    }
  }
  assert(found_single_camera_support);
  assert(found_multi_camera_support);

  std::vector<TsdfCameraCache, Eigen::aligned_allocator<TsdfCameraCache>> caches;
  for (std::size_t index = 0u; index < cameras.size(); ++index) {
    caches.emplace_back(grid, cameras[index], depths[index]);
  }
  TsdfVolume cached_raw(grid);
  TsdfVolume cached_confirmed(grid);
  const TsdfMultiViewStats cached_stats =
    fusion.integrateSnapshotCached(depths, cameras, caches, &cached_raw, &cached_confirmed);
  assert(cached_stats.confirmed_voxels == stats.confirmed_voxels);
  assert(cached_stats.rejected_voxels == stats.rejected_voxels);
  assert(cached_stats.sign_conflict_voxels == stats.sign_conflict_voxels);
  for (std::size_t index = 0u; index < raw.size(); ++index) {
    assert(raw.weight(index) == cached_raw.weight(index));
    assert(raw.flags(index) == cached_raw.flags(index));
    assert(confirmed.weight(index) == cached_confirmed.weight(index));
    assert(confirmed.flags(index) == cached_confirmed.flags(index));
    assert(std::fabs(raw.tsdf(index) - cached_raw.tsdf(index)) < 1.0e-6f);
    assert(std::fabs(confirmed.tsdf(index) - cached_confirmed.tsdf(index)) < 1.0e-6f);
  }

  std::vector<std::vector<std::uint8_t>> view_bytes(cameras.size());
  std::vector<ConstDepthImageView> views;
  std::vector<TsdfCameraCache, Eigen::aligned_allocator<TsdfCameraCache>> view_caches;
  views.reserve(depths.size());
  view_caches.reserve(depths.size());
  for (std::size_t camera_index = 0u; camera_index < depths.size(); ++camera_index) {
    const DepthImage & depth = depths[camera_index];
    view_bytes[camera_index].resize(depth.size() * sizeof(std::uint16_t));
    for (std::size_t pixel = 0u; pixel < depth.size(); ++pixel) {
      const std::uint16_t value = depth.atOffset(pixel);
      view_bytes[camera_index][2u * pixel] = static_cast<std::uint8_t>(value);
      view_bytes[camera_index][2u * pixel + 1u] = static_cast<std::uint8_t>(value >> 8u);
    }
    views.emplace_back(
      &view_bytes[camera_index][0], depth.width(), depth.height(),
      depth.rowStridePixels() * sizeof(std::uint16_t), depth.depthScale(), depth.invalidValue(),
      false);
    view_caches.emplace_back(grid, cameras[camera_index], views.back());
  }
  TsdfVolume view_raw(grid);
  TsdfVolume view_confirmed(grid);
  const TsdfMultiViewStats view_stats =
    fusion.integrateSnapshotCached(views, cameras, view_caches, &view_raw, &view_confirmed);
  assert(view_stats.confirmed_voxels == cached_stats.confirmed_voxels);
  assert(view_stats.rejected_voxels == cached_stats.rejected_voxels);
  assert(view_stats.sign_conflict_voxels == cached_stats.sign_conflict_voxels);
  for (std::size_t index = 0u; index < raw.size(); ++index) {
    assert(cached_raw.weight(index) == view_raw.weight(index));
    assert(cached_raw.flags(index) == view_raw.flags(index));
    assert(cached_confirmed.weight(index) == view_confirmed.weight(index));
    assert(cached_confirmed.flags(index) == view_confirmed.flags(index));
    assert(std::fabs(cached_raw.tsdf(index) - view_raw.tsdf(index)) < 1.0e-6f);
    assert(std::fabs(cached_confirmed.tsdf(index) - view_confirmed.tsdf(index)) < 1.0e-6f);
  }

  EsdfVolume safety_esdf(grid);
  EsdfCalculatorEuclidean().calculate(confirmed, &safety_esdf);
  for (std::size_t index = 0u; index < safety_esdf.size(); ++index) {
    if (VoxelFlags::has(safety_esdf.flags(index), VoxelFlags::Free)) {
      assert(confirmed.weight(index) != 0u);
      assert(fusion.cameraSupport(index) != 0u);
    }
    if (VoxelFlags::has(safety_esdf.flags(index), VoxelFlags::NearSurface)) {
      assert(confirmed.weight(index) != 0u);
      assert(
        (fusion.cameraSupport(index) &
         static_cast<std::uint8_t>(fusion.cameraSupport(index) - 1u)) != 0u);
    }
  }
  std::cout << "TSDF multi-view fusion test passed\n";
  return 0;
}
