// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <Eigen/Core>
#include <cassert>
#include <cmath>
#include <iostream>
#include <tsdf_esdf/esdf/esdf_query_reference.hpp>
#include <tsdf_esdf/field/voxel_flags.hpp>
#include <tsdf_esdf/synthetic/ground_truth_field.hpp>
#include <tsdf_esdf/synthetic/scene.hpp>
#include <tsdf_esdf/synthetic/sphere.hpp>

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

  const Grid grid(3, 3, 3, 1.0f, Eigen::Vector3f::Zero());
  EsdfVolume esdf(grid);
  for (std::size_t index = 0u; index < esdf.size(); ++index) {
    int x = 0;
    int y = 0;
    int z = 0;
    grid.coordinates(index, &x, &y, &z);
    esdf.esdfData()[index] =
      static_cast<float>(x) + 2.0f * static_cast<float>(y) + 3.0f * static_cast<float>(z);
    esdf.flagsData()[index] = VoxelFlags::Observed;
  }

  const EsdfQueryReference query(esdf);
  const EsdfSample sample = query.query(Eigen::Vector3f(1.0f, 1.0f, 1.0f));
  assert(sample.valid());
  assert(sample.status == static_cast<std::uint8_t>(EsdfSampleValid));
  requireNear(sample.distance_m, 3.0f, 1e-6f);
  requireNear(sample.gradient.x(), 1.0f, 1e-6f);
  requireNear(sample.gradient.y(), 2.0f, 1e-6f);
  requireNear(sample.gradient.z(), 3.0f, 1e-6f);
  assert(sample.grid_version == query.gridVersion());

  const EsdfSample outside = query.query(Eigen::Vector3f(-0.1f, 1.0f, 1.0f));
  assert(!outside.valid());
  assert(outside.status == static_cast<std::uint8_t>(EsdfSampleOutside));
  assert(std::isinf(outside.distance_m));

  esdf.flagsData()[grid.index(1, 1, 1)] = static_cast<std::uint8_t>(VoxelFlags::Unseen);
  const EsdfSample unseen = query.query(Eigen::Vector3f(1.0f, 1.0f, 1.0f));
  assert(!unseen.valid());
  assert(unseen.status == static_cast<std::uint8_t>(EsdfSampleUnseen));
  assert(std::isinf(unseen.distance_m));

  esdf.flagsData()[grid.index(1, 1, 1)] = static_cast<std::uint8_t>(VoxelFlags::RobotMask);
  const EsdfSample masked = query.query(Eigen::Vector3f(1.0f, 1.0f, 1.0f));
  assert(!masked.valid());
  assert(masked.status == static_cast<std::uint8_t>(EsdfSampleMasked));

  SyntheticScene sphere_scene;
  sphere_scene.addSphere(Sphere(Eigen::Vector3f(0.0f, 0.0f, 0.0f), 0.6f));
  const GroundTruthField sphere_truth(sphere_scene);
  const Grid sphere_grid(20, 20, 20, 0.1f, Eigen::Vector3f(-1.0f, -1.0f, -1.0f));
  EsdfVolume sphere_esdf(sphere_grid);
  for (std::size_t index = 0u; index < sphere_esdf.size(); ++index) {
    int x = 0;
    int y = 0;
    int z = 0;
    sphere_grid.coordinates(index, &x, &y, &z);
    sphere_esdf.esdfData()[index] = sphere_truth.signedDistance(sphere_grid.voxelCenter(x, y, z));
    sphere_esdf.flagsData()[index] = VoxelFlags::Observed;
  }
  const EsdfQueryReference sphere_query(sphere_esdf);
  const Eigen::Vector3f query_point(0.235f, -0.165f, 0.125f);
  const EsdfSample sphere_sample = sphere_query.query(query_point);
  assert(sphere_sample.valid());
  const float expected_distance = sphere_truth.signedDistance(query_point);
  const Eigen::Vector3f expected_gradient = sphere_truth.normalAt(query_point);
  requireNear(sphere_sample.distance_m, expected_distance, 0.02f);
  assert(sphere_sample.gradient.dot(expected_gradient) > 0.9f);

  std::cout << "Wave 5 ESDF query tests passed\n";
  return 0;
}
