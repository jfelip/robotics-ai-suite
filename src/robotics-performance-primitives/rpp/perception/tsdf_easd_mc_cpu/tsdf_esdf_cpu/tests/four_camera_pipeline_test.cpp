// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <string>
#include <tsdf_esdf/esdf/esdf_calculator_wavefront.hpp>
#include <tsdf_esdf/field/esdf_volume.hpp>
#include <tsdf_esdf/field/tsdf_volume.hpp>
#include <tsdf_esdf/field/voxel_flags.hpp>
#include <tsdf_esdf/geometry/grid.hpp>
#include <tsdf_esdf/input/camera_model.hpp>
#include <tsdf_esdf/snapshot/field_snapshot.hpp>
#include <tsdf_esdf/surface/marching_cubes_reference.hpp>
#include <tsdf_esdf/synthetic/depth_generator.hpp>
#include <tsdf_esdf/synthetic/scene.hpp>
#include <tsdf_esdf/synthetic/sphere.hpp>
#include <tsdf_esdf/tsdf/tsdf_integrator_reference.hpp>
#include <tsdf_esdf/tsdf/tsdf_robot_mask.hpp>
#include <vector>

namespace
{

Eigen::Isometry3f cameraPose(int camera_index)
{
  Eigen::Isometry3f pose = Eigen::Isometry3f::Identity();
  pose.translation() = Eigen::Vector3f(
    (camera_index & 1) == 0 ? -0.12f : 0.12f, (camera_index & 2) == 0 ? -0.12f : 0.12f, 0.0f);
  return pose;
}

}  // namespace

int main()
{
  using namespace tsdf_esdf;
  using namespace tsdf_esdf::synthetic;

  const Grid grid(20, 20, 20, 0.05f, Eigen::Vector3f(-0.5f, -0.5f, 0.8f), "base_link");
  SyntheticScene scene;
  scene.addSphere(Sphere(Eigen::Vector3f(0.0f, 0.0f, 1.3f), 0.22f));
  const TsdfIntegratorReference integrator(0.12f);
  std::vector<CameraModel> cameras;
  std::vector<DepthImage> depths;
  cameras.reserve(4u);
  depths.reserve(4u);
  for (int camera_index = 0; camera_index < 4; ++camera_index) {
    CameraModel camera(96, 72, 72.0f, 72.0f, 47.5f, 35.5f, Transform(cameraPose(camera_index)));
    camera.setOpticalFrameId("camera_" + std::to_string(camera_index) + "_depth_optical_frame");
    camera.setBaseFrameId("base_link");
    camera.validateForGrid(grid.frameId());
    DepthImage depth = DepthGenerator(camera, scene, 0.001f, 0.8f, 3.0f).generate();
    depth.setFrameId(camera.opticalFrameId());
    depth.setSequence(static_cast<std::uint64_t>(camera_index));
    depth.setTimestampNanoseconds(1000000000u + static_cast<std::uint64_t>(camera_index));
    cameras.push_back(camera);
    depths.push_back(depth);
  }
  TsdfVolume tsdf(grid);
  std::size_t total_updates = 0u;
  for (int camera_index = 0; camera_index < 4; ++camera_index) {
    const TsdfIntegrationStats stats = integrator.integrate(
      depths[static_cast<std::size_t>(camera_index)],
      cameras[static_cast<std::size_t>(camera_index)], &tsdf);
    total_updates += stats.updated_voxels;
    assert(stats.projected_voxels > 0u);
    assert(stats.valid_depth_samples > 0u);
    assert(stats.updated_voxels > 0u);
  }
  assert(total_updates > 0u);

  std::array<int, 4> order = {{0, 1, 2, 3}};
  std::size_t permutation_count = 0u;
  do {
    TsdfVolume permutation_tsdf(grid);
    for (int position = 0; position < 4; ++position) {
      const std::size_t camera_index =
        static_cast<std::size_t>(order[static_cast<std::size_t>(position)]);
      integrator.integrate(depths[camera_index], cameras[camera_index], &permutation_tsdf);
    }
    for (std::size_t index = 0u; index < tsdf.size(); ++index) {
      const float difference = std::fabs(tsdf.tsdf(index) - permutation_tsdf.tsdf(index));
      assert(
        difference <=
        1e-6f +
          1e-6f * std::max(std::fabs(tsdf.tsdf(index)), std::fabs(permutation_tsdf.tsdf(index))));
      assert(tsdf.weight(index) == permutation_tsdf.weight(index));
      assert(tsdf.flags(index) == permutation_tsdf.flags(index));
    }
    ++permutation_count;
  } while (std::next_permutation(order.begin(), order.end()));
  assert(permutation_count == 24u);
  for (const DepthImage & depth : depths) {
    assert(depth.width() == 96 && depth.height() == 72);
  }

  std::size_t mask_index = grid.index(10, 10, 10);
  tsdf.weightData()[mask_index] = 1u;
  tsdf.tsdfData()[mask_index] = -0.1f;
  tsdf.flagsData()[mask_index] = VoxelFlags::Observed;
  TsdfRobotMask mask(grid);
  mask.setMasked(mask_index, true);
  mask.apply(&tsdf);
  assert(VoxelFlags::has(tsdf.flags(mask_index), VoxelFlags::RobotMask));
  assert(tsdf.weight(mask_index) == 0u);

  EsdfVolume esdf(grid);
  const EsdfWavefrontStats esdf_stats = EsdfCalculatorWavefront(0.0f).calculate(tsdf, &esdf);
  assert(esdf_stats.seed_voxels > 0u);
  assert(esdf_stats.valid_voxels > 0u);
  assert(VoxelFlags::has(esdf.flags(mask_index), VoxelFlags::RobotMask));
  assert(VoxelFlags::has(esdf.flags(mask_index), VoxelFlags::Invalid));
  assert(std::isinf(esdf.esdf(mask_index)));

  const Surface surface = MarchingCubesReference().extract(tsdf);
  assert(surface.triangleCount() > 0u);
  const FieldSnapshot snapshot(tsdf, esdf, surface);
  assert(snapshot.voxelCount() == grid.voxelCount());
  assert(snapshot.surfaceTriangleCount() == surface.triangleCount());
  assert(VoxelFlags::has(snapshot.tsdfFlags(mask_index), VoxelFlags::RobotMask));
  assert(VoxelFlags::has(snapshot.esdfFlags(mask_index), VoxelFlags::RobotMask));

  std::cout << "Wave 17 four-camera pipeline passed; updates " << total_updates << ", ESDF valid "
            << esdf_stats.valid_voxels << ", surface triangles " << surface.triangleCount() << "\n";
  return 0;
}
