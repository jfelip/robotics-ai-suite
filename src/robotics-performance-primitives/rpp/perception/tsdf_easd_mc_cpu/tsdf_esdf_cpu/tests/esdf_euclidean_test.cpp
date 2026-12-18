// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <Eigen/Core>
#include <algorithm>
#include <cassert>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <tsdf_esdf/esdf/esdf_calculator_euclidean.hpp>
#include <tsdf_esdf/esdf/esdf_calculator_wavefront.hpp>
#include <tsdf_esdf/field/voxel_flags.hpp>
#include <tsdf_esdf/synthetic/ground_truth_field.hpp>
#include <tsdf_esdf/synthetic/scene.hpp>
#include <tsdf_esdf/synthetic/sphere.hpp>
#include <vector>

namespace
{

std::vector<float> bruteForce(const tsdf_esdf::TsdfVolume & tsdf, float threshold)
{
  const tsdf_esdf::Grid & grid = tsdf.grid();
  std::vector<std::size_t> seeds;
  for (std::size_t index = 0u; index < tsdf.size(); ++index) {
    if (
      tsdf.weight(index) != 0u &&
      tsdf_esdf::VoxelFlags::has(tsdf.flags(index), tsdf_esdf::VoxelFlags::Observed) &&
      std::fabs(tsdf.tsdf(index)) <= threshold) {
      seeds.push_back(index);
    }
  }
  std::vector<float> result(tsdf.size(), std::numeric_limits<float>::infinity());
  for (std::size_t index = 0u; index < tsdf.size(); ++index) {
    if (
      tsdf.weight(index) == 0u ||
      !tsdf_esdf::VoxelFlags::has(tsdf.flags(index), tsdf_esdf::VoxelFlags::Observed)) {
      continue;
    }
    int x = 0;
    int y = 0;
    int z = 0;
    grid.coordinates(index, &x, &y, &z);
    float best_squared = std::numeric_limits<float>::infinity();
    for (const std::size_t seed : seeds) {
      int seed_x = 0;
      int seed_y = 0;
      int seed_z = 0;
      grid.coordinates(seed, &seed_x, &seed_y, &seed_z);
      const float dx = static_cast<float>(x - seed_x);
      const float dy = static_cast<float>(y - seed_y);
      const float dz = static_cast<float>(z - seed_z);
      best_squared = std::min(best_squared, dx * dx + dy * dy + dz * dz);
    }
    if (std::isfinite(best_squared)) {
      const float sign = tsdf.tsdf(index) < 0.0f ? -1.0f : 1.0f;
      result[index] = sign * std::sqrt(best_squared) * grid.voxelSize();
    }
  }
  return result;
}

void requireNear(float actual, float expected, float tolerance)
{
  assert(std::fabs(actual - expected) <= tolerance);
}

}  // namespace

int main()
{
  using namespace tsdf_esdf;
  using namespace tsdf_esdf::synthetic;

  const Grid grid(9, 9, 9, 0.2f, Eigen::Vector3f(-0.9f, -0.9f, -0.9f));
  TsdfVolume tsdf(grid);
  const std::size_t surface_index = grid.index(4, 4, 4);
  for (std::size_t index = 0u; index < tsdf.size(); ++index) {
    int x = 0;
    int y = 0;
    int z = 0;
    grid.coordinates(index, &x, &y, &z);
    tsdf.tsdfData()[index] = 1.0f;
    tsdf.weightData()[index] = 1u;
    tsdf.flagsData()[index] = VoxelFlags::Observed;
  }
  tsdf.tsdfData()[surface_index] = 0.0f;
  tsdf.tsdfData()[grid.index(3, 4, 4)] = -0.2f;

  EsdfVolume actual(grid);
  const EsdfEuclideanStats stats = EsdfCalculatorEuclidean(0.0f).calculate(tsdf, &actual);
  assert(stats.seed_voxels == 1u);
  assert(stats.valid_voxels == tsdf.size());
  assert(stats.transform_passes == 3u);
  const std::vector<float> expected = bruteForce(tsdf, 0.0f);
  float maximum_error = 0.0f;
  for (std::size_t index = 0u; index < tsdf.size(); ++index) {
    maximum_error = std::max(maximum_error, std::fabs(actual.esdf(index) - expected[index]));
    requireNear(actual.esdf(index), expected[index], 1e-5f);
  }
  requireNear(actual.esdf(grid.index(8, 4, 4)), 0.8f, 1e-5f);
  requireNear(actual.esdf(grid.index(3, 4, 4)), -0.2f, 1e-5f);

  tsdf.weightData()[grid.index(0, 0, 0)] = 0u;
  const EsdfEuclideanStats masked_stats = EsdfCalculatorEuclidean(0.0f).calculate(tsdf, &actual);
  assert(masked_stats.valid_voxels == tsdf.size() - 1u);
  assert(!std::isfinite(actual.esdf(grid.index(0, 0, 0))));

  const std::size_t robot_mask_index = grid.index(5, 4, 4);
  tsdf.weightData()[robot_mask_index] = 0u;
  tsdf.flagsData()[robot_mask_index] = VoxelFlags::RobotMask;
  const EsdfEuclideanStats robot_mask_stats =
    EsdfCalculatorEuclidean(0.0f).calculate(tsdf, &actual);
  assert(robot_mask_stats.seed_voxels == 1u);
  assert(robot_mask_stats.valid_voxels == tsdf.size() - 1u);
  requireNear(actual.esdf(robot_mask_index), 0.2f, 1e-5f);
  assert(VoxelFlags::has(actual.flags(robot_mask_index), VoxelFlags::Observed));
  assert(VoxelFlags::has(actual.flags(robot_mask_index), VoxelFlags::Free));
  assert(VoxelFlags::has(actual.flags(robot_mask_index), VoxelFlags::RobotMask));
  assert(!VoxelFlags::has(actual.flags(robot_mask_index), VoxelFlags::Invalid));

  EsdfVolume wavefront(grid);
  const EsdfWavefrontStats wavefront_mask_stats =
    EsdfCalculatorWavefront(0.0f).calculate(tsdf, &wavefront);
  assert(wavefront_mask_stats.seed_voxels == 1u);
  assert(wavefront_mask_stats.valid_voxels == tsdf.size() - 1u);
  requireNear(wavefront.esdf(robot_mask_index), 0.2f, 1e-5f);
  assert(VoxelFlags::has(wavefront.flags(robot_mask_index), VoxelFlags::Observed));
  assert(VoxelFlags::has(wavefront.flags(robot_mask_index), VoxelFlags::Free));
  assert(VoxelFlags::has(wavefront.flags(robot_mask_index), VoxelFlags::RobotMask));
  assert(!VoxelFlags::has(wavefront.flags(robot_mask_index), VoxelFlags::Invalid));

  SyntheticScene scene;
  scene.addSphere(Sphere(Eigen::Vector3f::Zero(), 0.5f));
  const GroundTruthField truth(scene);
  const Grid sphere_grid(16, 16, 16, 0.1f, Eigen::Vector3f(-0.8f, -0.8f, -0.8f));
  TsdfVolume sphere_tsdf(sphere_grid);
  for (std::size_t index = 0u; index < sphere_tsdf.size(); ++index) {
    int x = 0;
    int y = 0;
    int z = 0;
    sphere_grid.coordinates(index, &x, &y, &z);
    sphere_tsdf.tsdfData()[index] = truth.signedDistance(sphere_grid.voxelCenter(x, y, z));
    sphere_tsdf.weightData()[index] = 1u;
    sphere_tsdf.flagsData()[index] = VoxelFlags::Observed;
  }
  EsdfVolume sphere_esdf(sphere_grid);
  const EsdfEuclideanStats sphere_stats =
    EsdfCalculatorEuclidean(0.06f).calculate(sphere_tsdf, &sphere_esdf);
  assert(sphere_stats.seed_voxels > 0u);
  assert(sphere_stats.valid_voxels == sphere_tsdf.size());
  float maximum_analytic_error = 0.0f;
  const std::vector<float> sphere_expected = bruteForce(sphere_tsdf, 0.06f);
  float maximum_sphere_discrete_error = 0.0f;
  for (std::size_t index = 0u; index < sphere_tsdf.size(); ++index) {
    int x = 0;
    int y = 0;
    int z = 0;
    sphere_grid.coordinates(index, &x, &y, &z);
    const float analytic = truth.signedDistance(sphere_grid.voxelCenter(x, y, z));
    maximum_analytic_error =
      std::max(maximum_analytic_error, std::fabs(sphere_esdf.esdf(index) - analytic));
    maximum_sphere_discrete_error = std::max(
      maximum_sphere_discrete_error, std::fabs(sphere_esdf.esdf(index) - sphere_expected[index]));
  }
  requireNear(maximum_sphere_discrete_error, 0.0f, 1e-5f);
  assert(maximum_analytic_error < 0.2f);

  SyntheticScene two_sphere_scene;
  two_sphere_scene.addSphere(Sphere(Eigen::Vector3f(-0.35f, 0.0f, 0.0f), 0.35f));
  two_sphere_scene.addSphere(Sphere(Eigen::Vector3f(0.35f, 0.0f, 0.0f), 0.35f));
  const GroundTruthField two_sphere_truth(two_sphere_scene);
  const Grid two_sphere_grid(20, 12, 12, 0.1f, Eigen::Vector3f(-1.0f, -0.6f, -0.6f));
  TsdfVolume two_sphere_tsdf(two_sphere_grid);
  for (std::size_t index = 0u; index < two_sphere_tsdf.size(); ++index) {
    int x = 0;
    int y = 0;
    int z = 0;
    two_sphere_grid.coordinates(index, &x, &y, &z);
    two_sphere_tsdf.tsdfData()[index] =
      two_sphere_truth.signedDistance(two_sphere_grid.voxelCenter(x, y, z));
    two_sphere_tsdf.weightData()[index] = 1u;
    two_sphere_tsdf.flagsData()[index] = VoxelFlags::Observed;
  }
  EsdfVolume two_sphere_esdf(two_sphere_grid);
  const EsdfEuclideanStats two_sphere_stats =
    EsdfCalculatorEuclidean(0.06f).calculate(two_sphere_tsdf, &two_sphere_esdf);
  assert(two_sphere_stats.seed_voxels > 0u);
  assert(two_sphere_stats.valid_voxels == two_sphere_tsdf.size());
  float two_sphere_error = 0.0f;
  const std::vector<float> two_sphere_expected = bruteForce(two_sphere_tsdf, 0.06f);
  for (std::size_t index = 0u; index < two_sphere_tsdf.size(); ++index) {
    requireNear(two_sphere_esdf.esdf(index), two_sphere_expected[index], 1e-5f);
    int x = 0;
    int y = 0;
    int z = 0;
    two_sphere_grid.coordinates(index, &x, &y, &z);
    two_sphere_error = std::max(
      two_sphere_error, std::fabs(
                          two_sphere_esdf.esdf(index) -
                          two_sphere_truth.signedDistance(two_sphere_grid.voxelCenter(x, y, z))));
  }
  assert(two_sphere_error < 0.2f);

  TsdfVolume no_seed_tsdf(grid);
  for (std::size_t index = 0u; index < no_seed_tsdf.size(); ++index) {
    no_seed_tsdf.tsdfData()[index] = 1.0f;
    no_seed_tsdf.weightData()[index] = 1u;
    no_seed_tsdf.flagsData()[index] = VoxelFlags::Observed;
  }
  EsdfVolume no_seed_esdf(grid);
  const EsdfEuclideanStats no_seed_stats =
    EsdfCalculatorEuclidean(0.0f).calculate(no_seed_tsdf, &no_seed_esdf);
  assert(no_seed_stats.seed_voxels == 0u && no_seed_stats.valid_voxels == 0u);
  assert(std::isinf(no_seed_esdf.esdf(0u)));
  assert(VoxelFlags::has(no_seed_esdf.flags(0u), VoxelFlags::Invalid));

  const Grid crossing_grid(2, 1, 1, 0.1f, Eigen::Vector3f::Zero());
  TsdfVolume crossing_tsdf(crossing_grid);
  crossing_tsdf.tsdfData()[0u] = 0.25f;
  crossing_tsdf.tsdfData()[1u] = -0.25f;
  crossing_tsdf.weightData()[0u] = 1u;
  crossing_tsdf.weightData()[1u] = 1u;
  crossing_tsdf.flagsData()[0u] = VoxelFlags::Observed;
  crossing_tsdf.flagsData()[1u] = VoxelFlags::Observed;
  EsdfVolume crossing_esdf(crossing_grid);
  const EsdfEuclideanStats crossing_stats =
    EsdfCalculatorEuclidean().calculate(crossing_tsdf, &crossing_esdf);
  assert(crossing_stats.seed_voxels == 2u);
  assert(crossing_stats.valid_voxels == 2u);

  std::cout << std::fixed << std::setprecision(5)
            << "Wave 9 Euclidean ESDF tests passed; discrete max error " << maximum_error
            << ", analytic max error " << maximum_analytic_error << ", seeds "
            << sphere_stats.seed_voxels << ", two-sphere error " << two_sphere_error
            << ", work buffer " << sphere_stats.work_buffer_bytes << " bytes\n";
  return 0;
}
