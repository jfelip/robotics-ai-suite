// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <Eigen/Core>
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <tsdf_esdf/esdf/esdf_calculator_euclidean.hpp>
#include <tsdf_esdf/surface/marching_cubes_reference.hpp>
#include <tsdf_esdf/synthetic/depth_generator.hpp>
#include <tsdf_esdf/synthetic/scene.hpp>
#include <tsdf_esdf/synthetic/sphere.hpp>
#include <tsdf_esdf/tsdf/tsdf_integrator_cached.hpp>
#include <tsdf_esdf/tsdf/tsdf_integrator_reference.hpp>
#include <tsdf_esdf/tsdf/tsdf_integrator_simd.hpp>

namespace
{

void compareVolumes(
  const tsdf_esdf::TsdfVolume & left, const tsdf_esdf::TsdfVolume & right, float abs_tolerance,
  float relative_tolerance)
{
  assert(left.size() == right.size());
  for (std::size_t index = 0u; index < left.size(); ++index) {
    const float left_value = left.tsdf(index);
    const float right_value = right.tsdf(index);
    assert(std::isfinite(left_value) == std::isfinite(right_value));
    if (std::isfinite(left_value) && std::isfinite(right_value)) {
      const float difference = std::fabs(left_value - right_value);
      const float scale = std::max(std::fabs(left_value), std::fabs(right_value));
      assert(difference <= abs_tolerance + relative_tolerance * scale);
    }
    assert(left.weight(index) == right.weight(index));
    assert(left.flags(index) == right.flags(index));
  }
}

void compareEsdf(
  const tsdf_esdf::EsdfVolume & left, const tsdf_esdf::EsdfVolume & right, float tolerance)
{
  assert(left.size() == right.size());
  for (std::size_t index = 0u; index < left.size(); ++index) {
    if (std::isfinite(left.esdf(index)) && std::isfinite(right.esdf(index))) {
      assert(std::fabs(left.esdf(index) - right.esdf(index)) <= tolerance);
    } else {
      assert(!std::isfinite(left.esdf(index)) && !std::isfinite(right.esdf(index)));
    }
    assert(left.flags(index) == right.flags(index));
  }
}

void compareSurfaces(
  const tsdf_esdf::Surface & left, const tsdf_esdf::Surface & right, float tolerance)
{
  assert(left.vertexCount() == right.vertexCount());
  assert(left.normals().size() == right.normals().size());
  for (std::size_t index = 0u; index < left.vertexCount(); ++index) {
    assert((left.vertices()[index] - right.vertices()[index]).norm() <= tolerance);
    assert((left.normals()[index] - right.normals()[index]).norm() <= tolerance);
  }
}

}  // namespace

int main()
{
  using namespace tsdf_esdf;
  using namespace tsdf_esdf::synthetic;

  const Grid grid(32, 24, 20, 0.04f, Eigen::Vector3f(-0.64f, -0.48f, 0.1f), "base_link");
  CameraModel camera(96, 72, 72.0f, 72.0f, 47.5f, 35.5f, Transform::identity());
  camera.setOpticalFrameId("camera_depth_optical_frame");
  camera.setBaseFrameId("base_link");
  SyntheticScene scene;
  scene.addSphere(Sphere(Eigen::Vector3f(0.0f, 0.0f, 1.5f), 0.42f));
  scene.addSphere(Sphere(Eigen::Vector3f(0.25f, -0.18f, 1.2f), 0.18f));
  DepthImage depth = DepthGenerator(camera, scene, 0.001f, 0.1f, 4.0f).generate();
  depth.setFrameId(camera.opticalFrameId());
  const TsdfCameraCache cache(grid, camera);
  const TsdfIntegratorReference reference(0.12f, 100u);
  const TsdfIntegratorCached cached(0.12f, 100u);
  const TsdfIntegratorSimd simd(0.12f, 100u);

  TsdfVolume reference_volume(grid);
  TsdfVolume cached_volume(grid);
  TsdfVolume simd_volume(grid);
  const TsdfIntegrationStats reference_stats =
    reference.integrate(depth, camera, &reference_volume);
  const TsdfIntegrationStats cached_stats = cached.integrate(depth, cache, &cached_volume);
  const TsdfIntegrationStats simd_stats = simd.integrate(depth, cache, &simd_volume);
  assert(cache.matches(grid, camera, depth));
  Eigen::Isometry3f changed_pose = Eigen::Isometry3f::Identity();
  changed_pose.translation() = Eigen::Vector3f(0.01f, 0.0f, 0.0f);
  CameraModel changed_camera(96, 72, 72.0f, 72.0f, 47.5f, 35.5f, Transform(changed_pose));
  changed_camera.setOpticalFrameId(camera.opticalFrameId());
  changed_camera.setBaseFrameId(camera.baseFrameId());
  bool rejected_stale_cache = false;
  try {
    simd.integrate(depth, changed_camera, cache, &simd_volume);
  } catch (const std::invalid_argument &) {
    rejected_stale_cache = true;
  }
  assert(rejected_stale_cache);
  assert(reference_stats.projected_voxels == cached_stats.projected_voxels);
  assert(reference_stats.valid_depth_samples == cached_stats.valid_depth_samples);
  assert(reference_stats.updated_voxels == cached_stats.updated_voxels);
  assert(reference_stats.projected_voxels == simd_stats.projected_voxels);
  assert(reference_stats.valid_depth_samples == simd_stats.valid_depth_samples);
  assert(reference_stats.updated_voxels == simd_stats.updated_voxels);
  compareVolumes(reference_volume, cached_volume, 1e-6f, 1e-6f);
  compareVolumes(reference_volume, simd_volume, 1e-6f, 1e-6f);
  assert(
    std::memcmp(
      reference_volume.tsdfData(), cached_volume.tsdfData(),
      reference_volume.size() * sizeof(float)) == 0);
  assert(
    std::memcmp(
      reference_volume.tsdfData(), simd_volume.tsdfData(),
      reference_volume.size() * sizeof(float)) == 0);

  EsdfVolume reference_esdf(grid);
  EsdfVolume cached_esdf(grid);
  EsdfVolume simd_esdf(grid);
  const EsdfCalculatorEuclidean esdf_calculator;
  esdf_calculator.calculate(reference_volume, &reference_esdf);
  esdf_calculator.calculate(cached_volume, &cached_esdf);
  esdf_calculator.calculate(simd_volume, &simd_esdf);
  compareEsdf(reference_esdf, cached_esdf, 1e-6f);
  compareEsdf(reference_esdf, simd_esdf, 1e-6f);
  const MarchingCubesReference marching_cubes;
  const Surface reference_surface = marching_cubes.extract(reference_volume);
  const Surface cached_surface = marching_cubes.extract(cached_volume);
  const Surface simd_surface = marching_cubes.extract(simd_volume);
  compareSurfaces(reference_surface, cached_surface, 1e-6f);
  compareSurfaces(reference_surface, simd_surface, 1e-6f);

  // Exercise repeated fusion and the maximum-weight saturation path.
  reference_volume.reset();
  simd_volume.reset();
  for (int frame = 0; frame < 120; ++frame) {
    reference.integrate(depth, camera, &reference_volume);
    simd.integrate(depth, cache, &simd_volume);
  }
  compareVolumes(reference_volume, simd_volume, 1e-6f, 1e-6f);
  for (std::size_t index = 0u; index < simd_volume.size(); ++index) {
    assert(simd_volume.weight(index) <= 100u);
  }

  // Exercise invalid-depth fallback lanes.
  DepthImage sparse_depth = depth;
  for (int v = 0; v < sparse_depth.height(); v += 3) {
    for (int u = 0; u < sparse_depth.width(); u += 4) {
      sparse_depth.set(u, v, sparse_depth.invalidValue());
    }
  }
  reference_volume.reset();
  simd_volume.reset();
  reference.integrate(sparse_depth, camera, &reference_volume);
  simd.integrate(sparse_depth, cache, &simd_volume);
  compareVolumes(reference_volume, simd_volume, 1e-6f, 1e-6f);

  std::cout << "Wave 11 SIMD TSDF equivalence passed; voxels " << grid.voxelCount()
            << ", projected " << reference_stats.projected_voxels << ", updated "
            << reference_stats.updated_voxels << "\n";
  return 0;
}
