// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cassert>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <tsdf_esdf/surface/marching_cubes_reference.hpp>
#include <tsdf_esdf/synthetic/depth_generator.hpp>
#include <tsdf_esdf/synthetic/scene.hpp>
#include <tsdf_esdf/synthetic/sphere.hpp>
#include <tsdf_esdf/tsdf/tsdf_integrator_cached.hpp>

namespace
{

void requireNear(float actual, float expected, float tolerance)
{
  assert(std::fabs(actual - expected) <= tolerance);
}

}  // namespace

int main()
{
  using namespace tsdf_esdf;
  using namespace tsdf_esdf::synthetic;

  bool threw = false;
  try {
    TsdfIntegratorCached invalid(0.0f);
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  assert(threw);

  const Grid grid(12, 12, 12, 0.1f, Eigen::Vector3f(-0.6f, -0.6f, 0.05f), "base_link");
  CameraModel camera(32, 24, 4.0f, 4.0f, 15.5f, 11.5f, Transform::identity());
  camera.setOpticalFrameId("camera_depth_optical_frame");
  camera.setBaseFrameId("base_link");
  SyntheticScene scene;
  scene.addSphere(Sphere(Eigen::Vector3f(0.0f, 0.0f, 2.0f), 0.5f));
  DepthImage depth = DepthGenerator(camera, scene, 0.001f, 0.1f, 5.0f).generate();
  depth.setFrameId(camera.opticalFrameId());

  const TsdfCameraCache cache(grid, camera);
  assert(cache.size() == grid.voxelCount());
  assert(cache.regionVoxelCount() <= cache.size());
  assert(cache.cacheBytes() > 0u);
  assert(cache.matches(grid, camera, depth));
  const CameraModel changed_camera(32, 24, 4.1f, 4.0f, 15.5f, 11.5f, Transform::identity());
  assert(!cache.matches(grid, changed_camera, depth));
  const TsdfCameraCache fixed_cache(grid, camera, depth);
  assert(fixed_cache.matchesDepth(depth));
  DepthImage changed_scale(32, 24, 0.002f);
  changed_scale.setFrameId(camera.opticalFrameId());
  assert(!fixed_cache.matchesDepth(changed_scale));
  DepthImage changed_stride(32, 24, 0.001f, 40u);
  changed_stride.setFrameId(camera.opticalFrameId());
  assert(!fixed_cache.matchesDepth(changed_stride));
  const TsdfIntegratorReference reference(0.2f, 100u);
  const TsdfIntegratorCached cached(0.2f, 100u);
  TsdfVolume reference_volume(grid);
  TsdfVolume cached_volume(grid);
  const TsdfIntegrationStats reference_stats =
    reference.integrate(depth, camera, &reference_volume);
  const auto reference_start = std::chrono::steady_clock::now();
  const TsdfIntegrationStats cached_stats = cached.integrate(depth, cache, &cached_volume);
  const auto cached_end = std::chrono::steady_clock::now();
  assert(reference_stats.projected_voxels == cached_stats.projected_voxels);
  assert(reference_stats.valid_depth_samples == cached_stats.valid_depth_samples);
  assert(reference_stats.updated_voxels == cached_stats.updated_voxels);
  assert(reference_stats.projected_voxels == cache.projectedVoxelCount());
  for (std::size_t index = 0u; index < grid.voxelCount(); ++index) {
    requireNear(cached_volume.tsdf(index), reference_volume.tsdf(index), 1e-6f);
    assert(cached_volume.weight(index) == reference_volume.weight(index));
    assert(cached_volume.flags(index) == reference_volume.flags(index));
  }

  const Surface reference_surface = MarchingCubesReference().extract(reference_volume);
  const Surface cached_surface = MarchingCubesReference().extract(cached_volume);
  assert(cached_surface.vertexCount() == reference_surface.vertexCount());
  for (std::size_t index = 0u; index < cached_surface.vertexCount(); ++index) {
    requireNear(
      cached_surface.vertices()[index].x(), reference_surface.vertices()[index].x(), 1e-6f);
    requireNear(
      cached_surface.vertices()[index].y(), reference_surface.vertices()[index].y(), 1e-6f);
    requireNear(
      cached_surface.vertices()[index].z(), reference_surface.vertices()[index].z(), 1e-6f);
  }

  DepthImage invalid_depth(32, 24, 0.001f);
  invalid_depth.setFrameId(camera.opticalFrameId());
  const TsdfIntegrationStats invalid_stats = cached.integrate(invalid_depth, cache, &cached_volume);
  assert(invalid_stats.projected_voxels == cache.projectedVoxelCount());
  assert(invalid_stats.valid_depth_samples == 0u);
  assert(invalid_stats.updated_voxels == 0u);

  bool dimension_threw = false;
  try {
    DepthImage wrong_dimensions(31, 24, 0.001f);
    wrong_dimensions.setFrameId(camera.opticalFrameId());
    cached.integrate(wrong_dimensions, cache, &cached_volume);
  } catch (const std::invalid_argument &) {
    dimension_threw = true;
  }
  assert(dimension_threw);
  bool format_threw = false;
  try {
    cached.integrate(changed_scale, fixed_cache, &cached_volume);
  } catch (const std::invalid_argument &) {
    format_threw = true;
  }
  assert(format_threw);

  const double cached_ms =
    std::chrono::duration<double, std::milli>(cached_end - reference_start).count();
  std::cout << std::fixed << std::setprecision(3) << "Wave 8 cached TSDF tests passed; region "
            << cache.regionVoxelCount() << "/" << cache.size() << " voxels, cache "
            << cache.cacheBytes() << " bytes, " << "reference-to-cached interval " << cached_ms
            << " ms\n";
  return 0;
}
