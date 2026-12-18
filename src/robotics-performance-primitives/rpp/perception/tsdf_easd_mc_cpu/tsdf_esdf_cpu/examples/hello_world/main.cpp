// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <Eigen/Core>
#include <cmath>
#include <cstddef>
#include <iostream>
#include <tsdf_esdf/esdf/esdf_calculator_euclidean.hpp>
#include <tsdf_esdf/field/esdf_volume.hpp>
#include <tsdf_esdf/field/tsdf_volume.hpp>
#include <tsdf_esdf/geometry/grid.hpp>
#include <tsdf_esdf/input/camera_model.hpp>
#include <tsdf_esdf/surface/marching_cubes_reference.hpp>
#include <tsdf_esdf/synthetic/depth_generator.hpp>
#include <tsdf_esdf/synthetic/scene.hpp>
#include <tsdf_esdf/synthetic/sphere.hpp>
#include <tsdf_esdf/tsdf/tsdf_integrator_reference.hpp>

int main()
{
  using namespace tsdf_esdf;
  using namespace tsdf_esdf::synthetic;

  const Grid grid(24, 24, 24, 0.05f, Eigen::Vector3f(-0.6f, -0.6f, 0.8f), "base_link");
  CameraModel camera(96, 72, 72.0f, 72.0f, 47.5f, 35.5f, Transform::identity());
  camera.setOpticalFrameId("camera_depth_optical_frame");
  camera.setBaseFrameId("base_link");

  SyntheticScene scene;
  scene.addSphere(Sphere(Eigen::Vector3f(0.0f, 0.0f, 1.3f), 0.25f));
  DepthImage depth = DepthGenerator(camera, scene, 0.001f, 0.1f, 3.0f).generate();
  depth.setFrameId(camera.opticalFrameId());

  TsdfVolume tsdf(grid);
  const TsdfIntegrationStats integration =
    TsdfIntegratorReference(0.12f).integrate(depth, camera, &tsdf);
  EsdfVolume esdf(grid);
  const EsdfCalculatorEuclidean esdf_calculator;
  esdf_calculator.calculate(tsdf, &esdf);
  const Surface surface = MarchingCubesReference().extract(tsdf);

  std::size_t valid_esdf = 0u;
  for (std::size_t index = 0u; index < esdf.size(); ++index) {
    if (std::isfinite(esdf.esdf(index))) {
      ++valid_esdf;
    }
  }
  std::cout << "TSDF/ESDF example\n"
            << "  grid voxels: " << grid.voxelCount() << "\n"
            << "  projected voxels: " << integration.projected_voxels << "\n"
            << "  updated voxels: " << integration.updated_voxels << "\n"
            << "  valid ESDF voxels: " << valid_esdf << "\n"
            << "  surface triangles: " << surface.triangleCount() << "\n";
  return 0;
}