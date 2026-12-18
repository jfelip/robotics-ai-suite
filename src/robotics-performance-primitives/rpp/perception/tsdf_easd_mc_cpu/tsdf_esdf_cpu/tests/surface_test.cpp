// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <Eigen/Core>
#include <algorithm>
#include <cassert>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <tsdf_esdf/field/voxel_flags.hpp>
#include <tsdf_esdf/surface/marching_cubes_reference.hpp>
#include <tsdf_esdf/surface/surface_marker_geometry.hpp>
#include <tsdf_esdf/synthetic/sphere.hpp>

namespace
{

float metaballSignedField(
  const Eigen::Vector3f & point, const Eigen::Vector3f & first_center,
  const Eigen::Vector3f & second_center, float radius)
{
  const float radius_squared = radius * radius;
  const float first_distance_squared = std::max(1e-8f, (point - first_center).squaredNorm());
  const float second_distance_squared = std::max(1e-8f, (point - second_center).squaredNorm());
  return 1.0f - radius_squared / first_distance_squared - radius_squared / second_distance_squared;
}

Eigen::Vector3f metaballGradient(
  const Eigen::Vector3f & point, const Eigen::Vector3f & first_center,
  const Eigen::Vector3f & second_center, float radius)
{
  const float radius_squared = radius * radius;
  const Eigen::Vector3f first_offset = point - first_center;
  const Eigen::Vector3f second_offset = point - second_center;
  const float first_distance_squared = std::max(1e-8f, first_offset.squaredNorm());
  const float second_distance_squared = std::max(1e-8f, second_offset.squaredNorm());
  return 2.0f * radius_squared *
         (first_offset / (first_distance_squared * first_distance_squared) +
          second_offset / (second_distance_squared * second_distance_squared));
}

}  // namespace

int main()
{
  using namespace tsdf_esdf;

  const Grid case_grid(2, 2, 2, 1.0f, Eigen::Vector3f::Zero(), "base_link");
  const std::size_t case_count = case_grid.voxelCount();
  for (int case_index : {1, 3, 5, 10, 15, 127, 128, 255}) {
    TsdfVolume case_volume(case_grid);
    for (std::size_t index = 0u; index < case_count; ++index) {
      case_volume.weightData()[index] = 1u;
      case_volume.flagsData()[index] = VoxelFlags::Observed;
      case_volume.tsdfData()[index] = (case_index & (1 << static_cast<int>(index))) ? 1.0f : -1.0f;
    }
    const Surface case_surface = MarchingCubesReference().extract(case_volume);
    assert(case_surface.vertexCount() % 3u == 0u);
    for (const Eigen::Vector3f & vertex : case_surface.vertices()) {
      assert(vertex.allFinite());
    }
    for (const Eigen::Vector3f & normal : case_surface.normals()) {
      assert(normal.allFinite());
    }
  }

  TsdfVolume flat_volume(case_grid);
  for (std::size_t index = 0u; index < case_count; ++index) {
    flat_volume.weightData()[index] = 1u;
    flat_volume.flagsData()[index] = VoxelFlags::Observed;
    flat_volume.tsdfData()[index] = 0.0f;
  }
  const Surface flat_surface = MarchingCubesReference().extract(flat_volume);
  assert(flat_surface.vertexCount() == 0u);

  const Grid grid(4, 4, 4, 1.0f, Eigen::Vector3f::Zero());
  TsdfVolume tsdf(grid);
  for (std::size_t index = 0u; index < tsdf.size(); ++index) {
    int x = 0;
    int y = 0;
    int z = 0;
    grid.coordinates(index, &x, &y, &z);
    tsdf.tsdfData()[index] = static_cast<float>(x) - 1.5f;
    tsdf.weightData()[index] = 1u;
    tsdf.flagsData()[index] = VoxelFlags::Observed;
  }

  const Surface surface = MarchingCubesReference().extract(tsdf);
  const SurfaceMarkerGeometry marker_geometry = makeSurfaceMarkerGeometry(surface);
  assert(surface.vertexCount() > 0u);
  assert(surface.vertexCount() == surface.normals().size());
  assert(surface.vertexCount() == surface.scalarValues().size());
  assert(marker_geometry.points.size() == surface.vertexCount());
  assert(marker_geometry.normals.size() == surface.vertexCount());
  assert(marker_geometry.scalar_values.size() == surface.vertexCount());
  assert(marker_geometry.points.front() == surface.vertices().front());
  assert(surface.vertexCount() % 3u == 0u);
  for (std::size_t index = 0u; index < surface.vertexCount(); ++index) {
    const Eigen::Vector3f & vertex = surface.vertices()[index];
    const Eigen::Vector3f & normal = surface.normals()[index];
    assert(std::isfinite(vertex.x()) && std::isfinite(vertex.y()) && std::isfinite(vertex.z()));
    assert(std::isfinite(normal.x()) && std::isfinite(normal.y()) && std::isfinite(normal.z()));
    assert(std::fabs(vertex.x() - 2.0f) <= 1e-6f);
    assert(std::fabs(normal.norm() - 1.0f) <= 1e-6f);
    assert(std::fabs(surface.scalarValues()[index]) <= 1e-6f);
  }

  tsdf.flagsData()[grid.index(1, 1, 1)] = VoxelFlags::Unseen;
  const Surface incomplete_surface = MarchingCubesReference().extract(tsdf);
  assert(incomplete_surface.vertexCount() < surface.vertexCount());

  // Independent analytic oracle: every extracted vertex must lie near the
  // zero crossing of a signed-distance sphere, and its normal must point
  // outward. This catches disconnected or incorrectly oriented triangles.
  const Grid sphere_grid(24, 24, 24, 0.1f, Eigen::Vector3f(-1.2f, -1.2f, -1.2f));
  TsdfVolume sphere_tsdf(sphere_grid);
  const Eigen::Vector3f center(0.0f, 0.0f, 0.0f);
  const float radius = 0.65f;
  for (std::size_t index = 0u; index < sphere_tsdf.size(); ++index) {
    int x = 0;
    int y = 0;
    int z = 0;
    sphere_grid.coordinates(index, &x, &y, &z);
    const Eigen::Vector3f point = sphere_grid.voxelCenter(x, y, z);
    sphere_tsdf.tsdfData()[index] = (point - center).norm() - radius;
    sphere_tsdf.weightData()[index] = 1u;
    sphere_tsdf.flagsData()[index] = VoxelFlags::Observed;
  }
  const Surface sphere_surface = MarchingCubesReference().extract(sphere_tsdf);
  assert(sphere_surface.triangleCount() > 0u);
  float maximum_sphere_error = 0.0f;
  for (std::size_t index = 0u; index < sphere_surface.vertexCount(); ++index) {
    const Eigen::Vector3f offset = sphere_surface.vertices()[index] - center;
    maximum_sphere_error = std::max(maximum_sphere_error, std::fabs(offset.norm() - radius));
    assert(maximum_sphere_error <= 0.11f);
    assert(sphere_surface.normals()[index].dot(offset.normalized()) > 0.95f);
  }
  const float sphere_voxel_sizes[3] = {0.05f, 0.1f, 0.2f};
  const float sphere_error_limits[3] = {0.07f, 0.11f, 0.21f};
  for (int resolution = 0; resolution < 3; ++resolution) {
    const float voxel_size = sphere_voxel_sizes[resolution];
    const int dimension = static_cast<int>(std::lround(2.4f / voxel_size));
    const Grid resolution_grid(
      dimension, dimension, dimension, voxel_size, Eigen::Vector3f(-1.2f, -1.2f, -1.2f));
    TsdfVolume resolution_tsdf(resolution_grid);
    for (std::size_t index = 0u; index < resolution_tsdf.size(); ++index) {
      int x = 0;
      int y = 0;
      int z = 0;
      resolution_grid.coordinates(index, &x, &y, &z);
      resolution_tsdf.tsdfData()[index] =
        (resolution_grid.voxelCenter(x, y, z) - center).norm() - radius;
      resolution_tsdf.weightData()[index] = 1u;
      resolution_tsdf.flagsData()[index] = VoxelFlags::Observed;
    }
    const Surface resolution_surface = MarchingCubesReference().extract(resolution_tsdf);
    assert(resolution_surface.triangleCount() > 0u);
    float maximum_error = 0.0f;
    for (std::size_t index = 0u; index < resolution_surface.vertexCount(); ++index) {
      maximum_error = std::max(
        maximum_error, std::fabs((resolution_surface.vertices()[index] - center).norm() - radius));
    }
    assert(maximum_error <= sphere_error_limits[resolution]);
    std::cout << std::fixed << std::setprecision(3) << "Wave 6 sphere voxel " << voxel_size
              << " m: " << resolution_surface.triangleCount() << " triangles, max " << maximum_error
              << " m error\n";
  }
  const Surface refined_sphere_surface =
    MarchingCubesReference(ZeroCrossingInterpolation::CubicHermiteEdge).extract(sphere_tsdf);
  assert(refined_sphere_surface.triangleCount() > 0u);
  for (std::size_t index = 0u; index < refined_sphere_surface.vertexCount(); ++index) {
    const Eigen::Vector3f offset = refined_sphere_surface.vertices()[index] - center;
    assert(std::fabs(offset.norm() - radius) <= 0.11f);
    assert(refined_sphere_surface.normals()[index].dot(offset.normalized()) > 0.9f);
  }

  // Metaball oracle: two inverse-square density fields form one implicit
  // surface. The signed convention is retained: negative inside, positive
  // outside, with the zero crossing at density == 1.
  const Grid metaball_grid(32, 24, 24, 0.1f, Eigen::Vector3f(-1.6f, -1.2f, -1.2f));
  TsdfVolume metaball_tsdf(metaball_grid);
  const Eigen::Vector3f first_center(-0.45f, 0.0f, 0.0f);
  const Eigen::Vector3f second_center(0.45f, 0.0f, 0.0f);
  const float metaball_radius = 0.65f;
  for (std::size_t index = 0u; index < metaball_tsdf.size(); ++index) {
    int x = 0;
    int y = 0;
    int z = 0;
    metaball_grid.coordinates(index, &x, &y, &z);
    const Eigen::Vector3f point = metaball_grid.voxelCenter(x, y, z);
    metaball_tsdf.tsdfData()[index] =
      metaballSignedField(point, first_center, second_center, metaball_radius);
    metaball_tsdf.weightData()[index] = 1u;
    metaball_tsdf.flagsData()[index] = VoxelFlags::Observed;
  }
  const Surface metaball_surface = MarchingCubesReference().extract(metaball_tsdf);
  assert(metaball_surface.triangleCount() > 0u);
  float minimum_x = 1e9f;
  float maximum_x = -1e9f;
  for (std::size_t index = 0u; index < metaball_surface.vertexCount(); ++index) {
    const Eigen::Vector3f & vertex = metaball_surface.vertices()[index];
    const Eigen::Vector3f & normal = metaball_surface.normals()[index];
    const float field = metaballSignedField(vertex, first_center, second_center, metaball_radius);
    const Eigen::Vector3f gradient =
      metaballGradient(vertex, first_center, second_center, metaball_radius);
    assert(std::isfinite(field));
    assert(std::fabs(field) <= 0.35f);
    assert(std::fabs(normal.norm() - 1.0f) <= 1e-6f);
    assert(normal.dot(gradient.normalized()) > 0.9f);
    minimum_x = std::min(minimum_x, vertex.x());
    maximum_x = std::max(maximum_x, vertex.x());
  }
  assert(minimum_x < -0.5f);
  assert(maximum_x > 0.5f);

  std::cout << std::fixed << std::setprecision(3)
            << "Wave 6 surface extraction tests passed; sphere max error " << maximum_sphere_error
            << " m, metaball triangles " << metaball_surface.triangleCount() << "\n";
  return 0;
}
