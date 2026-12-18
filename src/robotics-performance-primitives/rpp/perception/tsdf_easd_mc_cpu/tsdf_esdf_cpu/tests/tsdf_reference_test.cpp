// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <Eigen/Geometry>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <tsdf_esdf/field/voxel_flags.hpp>
#include <tsdf_esdf/geometry/grid.hpp>
#include <tsdf_esdf/input/camera_model.hpp>
#include <tsdf_esdf/input/depth_image.hpp>
#include <tsdf_esdf/synthetic/depth_generator.hpp>
#include <tsdf_esdf/synthetic/scene.hpp>
#include <tsdf_esdf/synthetic/sphere.hpp>
#include <tsdf_esdf/tsdf/tsdf_integrator_reference.hpp>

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

  CameraModel camera(4, 4, 1.0f, 1.0f, 1.5f, 1.5f, Transform::identity());
  camera.setOpticalFrameId("camera_depth_optical_frame");
  camera.setBaseFrameId("base_link");
  const Grid grid(1, 1, 1, 1.0f, Eigen::Vector3f(-0.5f, -0.5f, 1.0f), "base_link");
  TsdfVolume volume(grid);
  DepthImage depth(4, 4, 0.1f);
  depth.setFrameId(camera.opticalFrameId());
  depth.set(1, 1, 20u);
  const TsdfIntegratorReference integrator(1.0f, 2u);
  assert(integrator.maximumWeight() == 2u);
  requireNear(integrator.truncationDistance(), 1.0f, 1e-6f);
  const TsdfIntegrationStats first = integrator.integrate(depth, camera, &volume);
  assert(
    first.projected_voxels == 1u && first.valid_depth_samples == 1u && first.updated_voxels == 1u);
  requireNear(volume.tsdf(0), 0.5f, 1e-6f);
  assert(volume.weight(0) == 1u);
  assert(VoxelFlags::has(volume.flags(0), VoxelFlags::Observed));

  depth.set(1, 1, 10u);
  integrator.integrate(depth, camera, &volume);
  requireNear(volume.tsdf(0), 0.0f, 1e-6f);
  assert(volume.weight(0) == 2u);

  depth.set(1, 1, 30u);
  integrator.integrate(depth, camera, &volume);
  requireNear(volume.tsdf(0), 0.5f, 1e-6f);
  assert(volume.weight(0) == 2u);

  volume.reset();
  depth.set(1, 1, 0u);
  const TsdfIntegrationStats invalid = integrator.integrate(depth, camera, &volume);
  assert(
    invalid.projected_voxels == 1u && invalid.valid_depth_samples == 0u &&
    invalid.updated_voxels == 0u);
  requireNear(volume.tsdf(0), 1.0f, 1e-6f);
  assert(volume.weight(0) == 0u && volume.flags(0) == 0u);

  const Grid sphere_grid(3, 3, 3, 0.5f, Eigen::Vector3f(-0.75f, -0.75f, 1.25f), "base_link");
  TsdfVolume sphere_volume(sphere_grid);
  DepthImage sphere_depth(4, 4, 0.1f);
  sphere_depth.setFrameId(camera.opticalFrameId());
  sphere_depth.set(1, 1, 15u);
  const TsdfIntegrationStats sphere_stats =
    integrator.integrate(sphere_depth, camera, &sphere_volume);
  assert(sphere_stats.updated_voxels > 0u);
  assert(sphere_volume.weight(sphere_grid.index(1, 1, 1)) == 1u);

  SyntheticScene synthetic_scene;
  synthetic_scene.addSphere(Sphere(Eigen::Vector3f(0.0f, 0.0f, 2.0f), 0.5f));
  CameraModel synthetic_camera(32, 24, 4.0f, 4.0f, 15.5f, 11.5f, Transform::identity());
  synthetic_camera.setOpticalFrameId("synthetic_depth_optical_frame");
  synthetic_camera.setBaseFrameId("base_link");
  DepthImage synthetic_depth =
    DepthGenerator(synthetic_camera, synthetic_scene, 0.001f, 0.1f, 5.0f).generate();
  synthetic_depth.setFrameId(synthetic_camera.opticalFrameId());
  TsdfVolume synthetic_volume(sphere_grid);
  const TsdfIntegrationStats synthetic_stats =
    integrator.integrate(synthetic_depth, synthetic_camera, &synthetic_volume);
  assert(synthetic_stats.updated_voxels > 0u);
  const std::size_t center_index = sphere_grid.index(1, 1, 1);
  assert(synthetic_volume.weight(center_index) > 0u);
  requireNear(synthetic_volume.tsdf(center_index), -0.5f, 1e-5f);

  std::cout << "Wave 3 reference TSDF tests passed\n";
  return 0;
}
