// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <Eigen/Geometry>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <functional>
#include <iostream>
#include <stdexcept>
#include <tsdf_esdf/field/esdf_volume.hpp>
#include <tsdf_esdf/field/product_views.hpp>
#include <tsdf_esdf/field/tsdf_volume.hpp>
#include <tsdf_esdf/field/voxel_flags.hpp>
#include <tsdf_esdf/geometry/grid.hpp>
#include <tsdf_esdf/geometry/transform.hpp>
#include <tsdf_esdf/input/camera_model.hpp>
#include <tsdf_esdf/input/depth_image.hpp>

namespace
{

void requireThrows(const std::function<void()> & operation)
{
  bool threw = false;
  try {
    operation();
  } catch (const std::out_of_range &) {
    threw = true;
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  assert(threw);
}

void requireNear(float actual, float expected) { assert(std::fabs(actual - expected) < 1e-5f); }

}  // namespace

int main()
{
  using namespace tsdf_esdf;

  const Eigen::Vector3f origin(-1.0f, 2.0f, 0.0f);
  const Grid grid(3, 2, 2, 0.25f, origin);
  assert(grid.nx() == 3 && grid.ny() == 2 && grid.nz() == 2);
  requireNear(grid.voxelSize(), 0.25f);
  requireNear(grid.origin().x(), -1.0f);
  requireNear(grid.origin().y(), 2.0f);
  requireNear(grid.origin().z(), 0.0f);
  requireNear(grid.extent().x(), 0.75f);
  requireNear(grid.extent().y(), 0.5f);
  requireNear(grid.extent().z(), 0.5f);
  assert(grid.containsPoint(origin));
  assert(grid.containsPoint(grid.voxelCenter(0, 0, 0)));
  assert(grid.containsPoint(grid.voxelCenter(2, 1, 1)));
  assert(!grid.containsPoint(origin - Eigen::Vector3f(1.0e-5f, 0.0f, 0.0f)));
  assert(!grid.containsPoint(origin + grid.extent()));
  assert(!grid.containsPoint(origin + Eigen::Vector3f(0.75f, 0.5f, 0.5f)));
  requireThrows([&]() { grid.index(-1, 0, 0); });
  requireThrows([&]() { grid.voxelCenter(3, 0, 0); });
  requireThrows([&]() { grid.coordinates(grid.voxelCount(), NULL, NULL, NULL); });
  requireThrows([&]() { grid.coordinates(0, NULL, NULL, NULL); });
  requireThrows([&]() { Grid bad(0, 1, 1, 0.1f, origin); });
  requireThrows([&]() { Grid bad(1, 1, 1, 0.0f, origin); });

  const Transform identity = Transform::identity();
  const Eigen::Vector3f point(0.25f, -0.5f, 2.0f);
  const Eigen::Vector3f identity_point = identity.transformPoint(point);
  requireNear(identity_point.x(), point.x());
  requireNear(identity_point.y(), point.y());
  requireNear(identity_point.z(), point.z());
  requireNear(identity.isometry().matrix()(0, 0), 1.0f);
  Eigen::Isometry3f isometry = Eigen::Isometry3f::Identity();
  isometry.translation() = Eigen::Vector3f(0.5f, 1.0f, 1.5f);
  const Transform translated(isometry);
  requireNear(translated.transformPoint(Eigen::Vector3f::Zero()).z(), 1.5f);

  DepthImage image(2, 2, 0.002f, 3u, 65535u);
  assert(image.width() == 2 && image.height() == 2);
  assert(image.rowStridePixels() == 3u);
  requireNear(image.depthScale(), 0.002f);
  assert(image.invalidValue() == 65535u && image.size() == 6u);
  image.setFrameId("camera_depth_optical_frame");
  image.setSequence(42u);
  assert(image.frameId() == "camera_depth_optical_frame" && image.sequence() == 42u);
  image.set(1, 1, 1000u);
  assert(image.data()[4] == 1000u && image.valid(1, 1));
  requireNear(image.depthMeters(1, 1), 2.0f);
  assert(!image.valid(0, 0));
  requireThrows([&]() { image.at(2, 0); });
  requireThrows([&]() { image.set(0, 2, 1u); });
  requireThrows([&]() { DepthImage bad(2, 2, 0.0f); });
  requireThrows([&]() { DepthImage bad(2, 2, 0.001f, 1u); });

  const Transform camera_pose(isometry);
  const CameraModel camera(10, 8, 4.0f, 5.0f, 5.0f, 4.0f, camera_pose);
  assert(camera.width() == 10 && camera.height() == 8);
  requireNear(camera.fx(), 4.0f);
  requireNear(camera.fy(), 5.0f);
  requireNear(camera.cx(), 5.0f);
  requireNear(camera.cy(), 4.0f);
  const Eigen::Vector3f ray_origin = camera.rayOriginBase();
  requireNear(ray_origin.x(), 0.5f);
  requireNear(ray_origin.y(), 1.0f);
  requireNear(ray_origin.z(), 1.5f);
  const Eigen::Vector3f ray_base = camera.rayDirectionBase(5.0f, 4.0f);
  requireNear(ray_base.x(), 0.0f);
  requireNear(ray_base.y(), 0.0f);
  requireNear(ray_base.z(), 1.0f);
  Eigen::Vector2f pixel;
  float depth = 0.0f;
  assert(camera.projectBasePoint(Eigen::Vector3f(0.5f, 1.0f, 2.5f), &pixel, &depth));
  requireNear(pixel.x(), 5.0f);
  requireNear(pixel.y(), 4.0f);
  requireNear(depth, 1.0f);
  assert(!camera.projectBasePoint(Eigen::Vector3f(0.5f, 1.0f, 2.5f), NULL, &depth));
  assert(!camera.projectBasePoint(Eigen::Vector3f(0.5f, 1.0f, 2.5f), &pixel, NULL));
  assert(!camera.projectBasePoint(Eigen::Vector3f(0.5f, 1.0f, 1.0f), &pixel, &depth));
  assert(!camera.projectBasePoint(Eigen::Vector3f(20.0f, 1.0f, 2.5f), &pixel, &depth));
  requireThrows([&]() { CameraModel bad(0, 8, 1.0f, 1.0f, 0.0f, 0.0f, identity); });

  assert(VoxelFlags::has(
    static_cast<std::uint8_t>(VoxelFlags::Observed | VoxelFlags::Free), VoxelFlags::Observed));
  assert(!VoxelFlags::has(static_cast<std::uint8_t>(VoxelFlags::Observed), VoxelFlags::Free));

  TsdfVolume tsdf(grid);
  assert(tsdf.grid().voxelCount() == grid.voxelCount());
  assert(
    tsdf.size() == 12u && tsdf.tsdfData() != NULL && tsdf.weightData() != NULL &&
    tsdf.flagsData() != NULL);
  tsdf.tsdfData()[5] = -0.5f;
  tsdf.weightData()[5] = 9u;
  tsdf.flagsData()[5] = VoxelFlags::Occupied;
  requireNear(tsdf.tsdf(5), -0.5f);
  assert(tsdf.weight(5) == 9u && tsdf.flags(5) == VoxelFlags::Occupied);

  EsdfVolume esdf(grid);
  assert(esdf.grid().voxelCount() == grid.voxelCount());
  assert(esdf.size() == 12u && esdf.esdfData() != NULL && esdf.flagsData() != NULL);
  esdf.esdfData()[5] = 0.75f;
  esdf.flagsData()[5] = VoxelFlags::Free;
  requireNear(esdf.esdf(5), 0.75f);
  assert(esdf.flags(5) == VoxelFlags::Free);

  MutableTsdfProductView tsdf_view = {
    {tsdf.tsdfData(), tsdf.size(), tsdf.size()},
    {tsdf.weightData(), tsdf.size(), tsdf.size()},
    {tsdf.flagsData(), tsdf.size(), tsdf.size()}};
  assert(tsdf_view.validFor(grid.voxelCount()));

  MutableEsdfProductView esdf_view = {
    {esdf.esdfData(), esdf.size(), esdf.size()}, {esdf.flagsData(), esdf.size(), esdf.size()}};
  assert(esdf_view.validFor(grid.voxelCount()));

  esdf_view.distances.data = NULL;
  assert(!esdf_view.validFor(grid.voxelCount()));

  std::cout << "Wave 1 API edge tests passed\n";
  return 0;
}
