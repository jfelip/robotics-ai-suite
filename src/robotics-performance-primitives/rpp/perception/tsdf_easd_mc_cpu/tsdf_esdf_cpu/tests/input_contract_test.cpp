// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cassert>
#include <cmath>
#include <stdexcept>
#include <tsdf_esdf/geometry/grid.hpp>
#include <tsdf_esdf/geometry/transform.hpp>
#include <tsdf_esdf/input/camera_model.hpp>
#include <tsdf_esdf/input/depth_image.hpp>

int main()
{
  using namespace tsdf_esdf;

  const Grid grid(2, 3, 4, 0.1f, Eigen::Vector3f(-0.1f, -0.2f, 0.0f));
  assert(grid.voxelCount() == 24u);
  assert(grid.index(1, 2, 3) == 23u);
  int x = 0;
  int y = 0;
  int z = 0;
  grid.coordinates(23u, &x, &y, &z);
  assert(x == 1 && y == 2 && z == 3);

  DepthImage image(4, 3, 0.001f, 6u, 65535u);
  image.set(2, 1, 1000u);
  assert(image.valid(2, 1));
  assert(!image.valid(0, 0));
  assert(std::fabs(image.depthMeters(2, 1) - 1.0f) < 1e-6f);
  image.setFrameId("camera_depth_optical_frame");
  image.setSequence(7u);
  image.setTimestampNanoseconds(1234u);
  assert(image.frameId() == "camera_depth_optical_frame");
  assert(image.sequence() == 7u && image.timestampNanoseconds() == 1234u);

  Eigen::Isometry3f pose = Eigen::Isometry3f::Identity();
  pose.translation() = Eigen::Vector3f(1.0f, 2.0f, 3.0f);
  Transform transform(pose);
  const Eigen::Vector3f point = transform.transformPoint(Eigen::Vector3f::Zero());
  assert((point - pose.translation()).norm() < 1e-6f);
  const Eigen::Vector3f recovered = transform.inverse().transformPoint(point);
  assert(recovered.norm() < 1e-6f);

  bool threw = false;
  try {
    Eigen::Isometry3f invalid = Eigen::Isometry3f::Identity();
    invalid.linear()(0, 0) = 2.0f;
    Transform bad(invalid);
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  assert(threw);

  CameraModel camera(4, 3, 2.0f, 2.0f, 1.5f, 1.0f, transform);
  camera.setOpticalFrameId("camera_optical_frame");
  camera.setBaseFrameId("base_link");
  assert(camera.opticalFrameId() == "camera_optical_frame");
  assert(camera.baseFrameId() == "base_link");
  camera.validateForGrid("base_link");
  threw = false;
  try {
    camera.validateForGrid("odom");
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  assert(threw);
  Eigen::Vector2f pixel;
  float depth = 0.0f;
  assert(camera.projectBasePoint(Eigen::Vector3f(1.0f, 2.0f, 4.0f), &pixel, &depth));
  assert(std::isfinite(depth) && depth > 0.0f);
  assert(!camera.projectBasePoint(Eigen::Vector3f(1.0f, 2.0f, 2.0f), &pixel, &depth));

  Eigen::Matrix3f optical_to_base;
  optical_to_base << 0.0f, 0.0f, 1.0f, -1.0f, 0.0f, 0.0f, 0.0f, -1.0f, 0.0f;
  Eigen::Isometry3f rotated_pose = Eigen::Isometry3f::Identity();
  rotated_pose.linear() = optical_to_base;
  CameraModel optical_camera(640, 480, 400.0f, 400.0f, 319.5f, 239.5f, Transform(rotated_pose));
  optical_camera.setOpticalFrameId("depth_optical");
  optical_camera.setBaseFrameId("base_link");
  const Eigen::Vector3f base_point = optical_camera.rayDirectionBase(319.5f, 239.5f);
  assert((base_point - Eigen::Vector3f::UnitX()).norm() < 1e-6f);
  assert(optical_camera.projectBasePoint(2.0f * Eigen::Vector3f::UnitX(), &pixel, &depth));
  assert(std::fabs(pixel.x() - 319.5f) < 1e-5f);
  assert(std::fabs(pixel.y() - 239.5f) < 1e-5f);
  assert(std::fabs(depth - 2.0f) < 1e-5f);
  return 0;
}
