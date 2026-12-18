// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <Eigen/Geometry>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <tsdf_esdf/field/esdf_volume.hpp>
#include <tsdf_esdf/field/tsdf_volume.hpp>
#include <tsdf_esdf/field/voxel_flags.hpp>
#include <tsdf_esdf/geometry/grid.hpp>
#include <tsdf_esdf/geometry/transform.hpp>
#include <tsdf_esdf/input/camera_model.hpp>
#include <tsdf_esdf/input/depth_image.hpp>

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

  const Eigen::Vector3f origin(1.0f, 2.0f, 3.0f);
  const Grid grid(2, 3, 4, 0.5f, origin);
  assert(grid.voxelCount() == 24u);
  assert(grid.index(1, 2, 3) == 23u);
  int x = -1;
  int y = -1;
  int z = -1;
  grid.coordinates(23u, &x, &y, &z);
  assert(x == 1 && y == 2 && z == 3);
  const Eigen::Vector3f center = grid.voxelCenter(1, 2, 3);
  requireNear(center.x(), 1.75f, 1e-6f);
  requireNear(center.y(), 3.25f, 1e-6f);
  requireNear(center.z(), 4.75f, 1e-6f);
  assert(grid.containsPoint(Eigen::Vector3f(1.01f, 2.01f, 3.01f)));
  assert(!grid.containsPoint(Eigen::Vector3f(2.0f, 2.0f, 3.0f)));

  Eigen::Isometry3f optical_to_base = Eigen::Isometry3f::Identity();
  optical_to_base.translation() = Eigen::Vector3f(1.0f, 2.0f, 3.0f);
  const Transform transform(optical_to_base);
  const Eigen::Vector3f local_point(0.5f, -0.5f, 1.0f);
  const Eigen::Vector3f base_point = transform.transformPoint(local_point);
  requireNear(transform.inverse().transformPoint(base_point).x(), local_point.x(), 1e-6f);
  requireNear(transform.inverse().transformPoint(base_point).y(), local_point.y(), 1e-6f);
  requireNear(transform.inverse().transformPoint(base_point).z(), local_point.z(), 1e-6f);

  DepthImage image(4, 2, 0.001f, 6u);
  image.set(2, 1, 1500u);
  assert(image.at(2, 1) == 1500u);
  assert(image.valid(2, 1));
  assert(!image.valid(0, 0));
  requireNear(image.depthMeters(2, 1), 1.5f, 1e-6f);
  assert(image.size() == 12u);

  const CameraModel camera(640, 480, 400.0f, 400.0f, 320.0f, 240.0f, transform);
  const Eigen::Vector3f ray = camera.rayDirectionOptical(320.0f, 240.0f);
  requireNear(ray.x(), 0.0f, 1e-6f);
  requireNear(ray.y(), 0.0f, 1e-6f);
  requireNear(ray.z(), 1.0f, 1e-6f);
  Eigen::Vector2f pixel;
  float axial_depth = 0.0f;
  assert(camera.projectBasePoint(Eigen::Vector3f(1.0f, 2.0f, 4.0f), &pixel, &axial_depth));
  requireNear(pixel.x(), 320.0f, 1e-6f);
  requireNear(pixel.y(), 240.0f, 1e-6f);
  requireNear(axial_depth, 1.0f, 1e-6f);
  assert(!camera.projectBasePoint(Eigen::Vector3f(1.0f, 2.0f, 2.0f), &pixel, &axial_depth));

  TsdfVolume tsdf(grid);
  assert(tsdf.size() == grid.voxelCount());
  requireNear(tsdf.tsdf(0), 1.0f, 1e-6f);
  assert(tsdf.weight(0) == 0u);
  tsdf.flagsData()[0] = static_cast<std::uint8_t>(VoxelFlags::Observed | VoxelFlags::Free);
  tsdf.tsdfData()[0] = -0.25f;
  tsdf.weightData()[0] = 7u;
  tsdf.reset();
  requireNear(tsdf.tsdf(0), 1.0f, 1e-6f);
  assert(tsdf.weight(0) == 0u && tsdf.flags(0) == 0u);

  EsdfVolume esdf(grid);
  assert(std::isinf(esdf.esdf(0)));
  esdf.flagsData()[0] = VoxelFlags::Observed;
  esdf.esdfData()[0] = 0.5f;
  esdf.reset();
  assert(std::isinf(esdf.esdf(0)) && esdf.flags(0) == 0u);

  std::cout << "Wave 1 geometry/storage tests passed\n";
  return 0;
}
