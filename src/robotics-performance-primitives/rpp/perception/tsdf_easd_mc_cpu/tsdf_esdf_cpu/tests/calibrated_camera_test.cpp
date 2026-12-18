// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <iostream>
#include <string>
#include <tsdf_esdf/field/tsdf_volume.hpp>
#include <tsdf_esdf/geometry/grid.hpp>
#include <tsdf_esdf/input/camera_model.hpp>
#include <tsdf_esdf/surface/marching_cubes_reference.hpp>
#include <tsdf_esdf/synthetic/calibrated_camera_fixture.hpp>
#include <tsdf_esdf/synthetic/depth_generator.hpp>
#include <tsdf_esdf/synthetic/scene.hpp>
#include <tsdf_esdf/synthetic/sphere.hpp>
#include <tsdf_esdf/tsdf/tsdf_integrator_reference.hpp>
#include <vector>

int main()
{
  using namespace tsdf_esdf;
  using namespace tsdf_esdf::synthetic;

  const std::vector<CalibratedCameraPose> cameras = calibratedCameraFixture();
  assert(cameras.size() == 4u);
  const Grid grid(30, 60, 30, 0.02f, Eigen::Vector3f(-0.2f, -0.6f, 0.0f), calibratedBaseFrame());
  SyntheticScene scene;
  scene.addSphere(Sphere(Eigen::Vector3f(0.40f, 0.0f, 0.30f), 0.12f));
  TsdfIntegratorReference integrator(0.03f);
  std::vector<CameraModel> camera_models;
  std::vector<DepthImage> depth_images;
  camera_models.reserve(cameras.size());
  depth_images.reserve(cameras.size());
  std::size_t total_valid_pixels = 0u;

  for (const CalibratedCameraPose & spec : cameras) {
    CameraModel camera(160, 120, 87.5f, 87.5f, 79.5f, 59.5f, Transform(spec.optical_to_base));
    camera.setOpticalFrameId(spec.name);
    camera.setBaseFrameId(grid.frameId());
    camera.validateForGrid(grid.frameId());
    DepthImage depth = DepthGenerator(camera, scene, 0.001f, 0.05f, 3.0f).generate();
    depth.setFrameId(spec.name);
    for (int v = 0; v < depth.height(); ++v) {
      for (int u = 0; u < depth.width(); ++u) {
        if (depth.valid(u, v)) {
          ++total_valid_pixels;
        }
      }
    }
    camera_models.push_back(camera);
    depth_images.push_back(depth);
  }
  assert(total_valid_pixels > 0u);

  TsdfVolume canonical(grid);
  for (std::size_t index = 0u; index < cameras.size(); ++index) {
    integrator.integrate(depth_images[index], camera_models[index], &canonical);
  }
  std::size_t observed_voxels = 0u;
  for (std::size_t index = 0u; index < canonical.size(); ++index) {
    if (canonical.weight(index) > 0u) {
      ++observed_voxels;
    }
  }
  assert(observed_voxels > 0u);
  assert(MarchingCubesReference().extract(canonical).triangleCount() > 0u);

  const std::array<std::array<int, 4>, 6> orders = {{
    {{0, 1, 2, 3}},
    {{3, 2, 1, 0}},
    {{1, 0, 3, 2}},
    {{2, 3, 0, 1}},
    {{0, 2, 1, 3}},
    {{3, 1, 2, 0}},
  }};
  for (const std::array<int, 4> & order : orders) {
    TsdfVolume permutation(grid);
    for (int position = 0; position < 4; ++position) {
      const std::size_t index = static_cast<std::size_t>(order[static_cast<std::size_t>(position)]);
      integrator.integrate(depth_images[index], camera_models[index], &permutation);
    }
    for (std::size_t index = 0u; index < canonical.size(); ++index) {
      const float difference = std::fabs(canonical.tsdf(index) - permutation.tsdf(index));
      assert(
        difference <=
        1.0e-6f +
          1.0e-6f * std::max(std::fabs(canonical.tsdf(index)), std::fabs(permutation.tsdf(index))));
      assert(canonical.weight(index) == permutation.weight(index));
      assert(canonical.flags(index) == permutation.flags(index));
    }
  }

  std::cout << "Wave 22 calibrated camera fixture passed; cameras " << cameras.size()
            << ", valid depth pixels " << total_valid_pixels << ", observed voxels "
            << observed_voxels << "\n";
  return 0;
}
