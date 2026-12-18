// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <tsdf_esdf/esdf/esdf_calculator_euclidean.hpp>
#include <tsdf_esdf/field/esdf_volume.hpp>
#include <tsdf_esdf/field/tsdf_volume.hpp>
#include <tsdf_esdf/geometry/grid.hpp>
#include <tsdf_esdf/input/camera_model.hpp>
#include <tsdf_esdf/snapshot/field_snapshot.hpp>
#include <tsdf_esdf/surface/marching_cubes_reference.hpp>
#include <tsdf_esdf/synthetic/depth_generator.hpp>
#include <tsdf_esdf/synthetic/scene.hpp>
#include <tsdf_esdf/synthetic/sphere.hpp>
#include <tsdf_esdf/tsdf/tsdf_integrator_reference.hpp>

namespace
{

Eigen::Isometry3f cameraPose(int camera_index)
{
  Eigen::Isometry3f pose = Eigen::Isometry3f::Identity();
  pose.translation() = Eigen::Vector3f(
    (camera_index & 1) == 0 ? 0.0f : 0.8f, (camera_index & 2) == 0 ? -0.6f : 0.6f, 0.6f);
  const Eigen::Vector3f target(0.4f, 0.0f, 0.3f);
  const Eigen::Vector3f forward = (target - pose.translation()).normalized();
  Eigen::Vector3f up = Eigen::Vector3f::UnitZ();
  if (std::fabs(up.dot(forward)) > 0.95f) {
    up = Eigen::Vector3f::UnitY();
  }
  up = (up - forward * up.dot(forward)).normalized();
  const Eigen::Vector3f right = forward.cross(up).normalized();
  pose.linear().col(0) = right;
  pose.linear().col(1) = -up;
  pose.linear().col(2) = forward;
  return pose;
}

void cameraVolumeClipPlanes(
  const tsdf_esdf::CameraModel & camera, const tsdf_esdf::Grid & grid, float * near_m,
  float * far_m)
{
  const Eigen::Vector3f minimum = grid.origin();
  const Eigen::Vector3f maximum = minimum + grid.extent();
  float minimum_depth = std::numeric_limits<float>::infinity();
  float maximum_depth = 0.0f;
  for (int corner = 0; corner < 8; ++corner) {
    const Eigen::Vector3f point(
      (corner & 1) == 0 ? minimum.x() : maximum.x(), (corner & 2) == 0 ? minimum.y() : maximum.y(),
      (corner & 4) == 0 ? minimum.z() : maximum.z());
    const float depth = camera.opticalToBase().inverse().transformPoint(point).z();
    if (depth > 0.0f) {
      minimum_depth = std::min(minimum_depth, depth);
      maximum_depth = std::max(maximum_depth, depth);
    }
  }
  assert(std::isfinite(minimum_depth) && maximum_depth > minimum_depth);
  const float margin = std::max(2.0f * grid.voxelSize(), 0.01f * (maximum_depth - minimum_depth));
  *near_m = std::max(0.5f * grid.voxelSize(), minimum_depth - margin);
  *far_m = maximum_depth + margin;
  assert(*near_m > 0.0f && *far_m > *near_m);
}

bool sphereFitsImage(
  const tsdf_esdf::CameraModel & camera, const Eigen::Vector3f & center, float radius)
{
  const Eigen::Vector3f center_optical = camera.opticalToBase().inverse().transformPoint(center);
  const float center_distance = center_optical.norm();
  if (!(center_optical.z() > radius) || !(center_distance > radius)) {
    return false;
  }
  const float angular_radius = std::asin(radius / center_distance);
  const float horizontal_limit = std::atan(
    std::max(camera.cx(), static_cast<float>(camera.width()) - camera.cx()) / camera.fx());
  const float vertical_limit = std::atan(
    std::max(camera.cy(), static_cast<float>(camera.height()) - camera.cy()) / camera.fy());
  return std::atan2(std::fabs(center_optical.x()), center_optical.z()) + angular_radius <=
           horizontal_limit &&
         std::atan2(std::fabs(center_optical.y()), center_optical.z()) + angular_radius <=
           vertical_limit;
}

bool expectedSphereDepth(
  const tsdf_esdf::CameraModel & camera, int u, int v, const Eigen::Vector3f & center, float radius,
  float near_m, float far_m, float scale, std::uint16_t invalid, std::uint16_t * raw)
{
  const Eigen::Vector3f origin = camera.rayOriginBase();
  const Eigen::Vector3f direction =
    camera.rayDirectionBase(static_cast<float>(u) + 0.5f, static_cast<float>(v) + 0.5f);
  const Eigen::Vector3f offset = origin - center;
  const float b = 2.0f * offset.dot(direction);
  const float c = offset.squaredNorm() - radius * radius;
  const float discriminant = b * b - 4.0f * direction.squaredNorm() * c;
  if (!(discriminant >= 0.0f)) {
    *raw = invalid;
    return false;
  }
  const float root = std::sqrt(discriminant);
  const float denominator = 2.0f * direction.squaredNorm();
  const float t0 = (-b - root) / denominator;
  const float t1 = (-b + root) / denominator;
  const float distance = t0 > 0.0f ? t0 : t1;
  if (!(distance > 0.0f)) {
    *raw = invalid;
    return false;
  }
  const Eigen::Vector3f hit = origin + distance * direction;
  const float axial = camera.opticalToBase().inverse().transformPoint(hit).z();
  if (axial < near_m || axial > far_m) {
    *raw = invalid;
    return false;
  }
  const long long quantized =
    static_cast<long long>(std::llround(static_cast<double>(axial / scale)));
  if (
    quantized <= 0 ||
    quantized > static_cast<long long>(std::numeric_limits<std::uint16_t>::max()) ||
    quantized == static_cast<long long>(invalid)) {
    *raw = invalid;
    return false;
  }
  *raw = static_cast<std::uint16_t>(quantized);
  return true;
}

}  // namespace

int main()
{
  using namespace tsdf_esdf;
  using namespace tsdf_esdf::synthetic;

  const Grid grid(40, 60, 30, 0.020f, Eigen::Vector3f(0.0f, -0.6f, 0.0f), "base_link");
  const Eigen::Vector3f sphere_center(0.40f, 0.0f, 0.30f);
  const float sphere_radius = 0.12f;
  const float depth_scale = 0.001f;
  const std::uint16_t invalid_value = 0u;
  const float truncation_distance = std::max(3.0f * grid.voxelSize(), 2.0f * depth_scale);
  assert(truncation_distance >= 2.0f * grid.voxelSize());
  assert(truncation_distance <= 0.5f * sphere_radius);
  SyntheticScene scene;
  scene.addSphere(Sphere(sphere_center, sphere_radius));

  TsdfVolume tsdf(grid);
  std::size_t total_valid_pixels = 0u;
  std::size_t total_updates = 0u;
  for (int camera_index = 0; camera_index < 4; ++camera_index) {
    CameraModel camera(
      1280, 720, 700.0f, 700.0f, 639.5f, 359.5f, Transform(cameraPose(camera_index)));
    camera.setOpticalFrameId("camera_" + std::to_string(camera_index) + "_depth_optical_frame");
    camera.setBaseFrameId("base_link");
    camera.validateForGrid(grid.frameId());
    assert(sphereFitsImage(camera, sphere_center, sphere_radius));
    float near_m = 0.0f;
    float far_m = 0.0f;
    cameraVolumeClipPlanes(camera, grid, &near_m, &far_m);
    const float sphere_axial = camera.opticalToBase().inverse().transformPoint(sphere_center).z();
    assert(sphere_axial - sphere_radius >= near_m);
    assert(sphere_axial + sphere_radius <= far_m);

    DepthImage depth =
      DepthGenerator(camera, scene, depth_scale, near_m, far_m, invalid_value).generate();
    depth.setFrameId(camera.opticalFrameId());
    depth.setSequence(static_cast<std::uint64_t>(camera_index));
    depth.setTimestampNanoseconds(1000000000u + static_cast<std::uint64_t>(camera_index));

    std::size_t valid_pixels = 0u;
    for (int v = 0; v < depth.height(); ++v) {
      for (int u = 0; u < depth.width(); ++u) {
        std::uint16_t expected = invalid_value;
        const bool expected_valid = expectedSphereDepth(
          camera, u, v, sphere_center, sphere_radius, near_m, far_m, depth_scale, invalid_value,
          &expected);
        assert(depth.at(u, v) == expected);
        assert(depth.valid(u, v) == expected_valid);
        if (expected_valid) {
          ++valid_pixels;
        }
      }
    }
    assert(valid_pixels > 0u);
    total_valid_pixels += valid_pixels;

    DepthImage wrong_depth_frame = depth;
    wrong_depth_frame.setFrameId("wrong_optical_frame");
    bool rejected_wrong_depth_frame = false;
    try {
      TsdfIntegratorReference(0.06f).integrate(wrong_depth_frame, camera, &tsdf);
    } catch (const std::invalid_argument &) {
      rejected_wrong_depth_frame = true;
    }
    assert(rejected_wrong_depth_frame);

    CameraModel wrong_base_camera = camera;
    wrong_base_camera.setBaseFrameId("odom");
    bool rejected_wrong_base_frame = false;
    try {
      TsdfIntegratorReference(0.06f).integrate(depth, wrong_base_camera, &tsdf);
    } catch (const std::invalid_argument &) {
      rejected_wrong_base_frame = true;
    }
    assert(rejected_wrong_base_frame);

    const TsdfIntegrationStats stats =
      TsdfIntegratorReference(truncation_distance).integrate(depth, camera, &tsdf);
    assert(stats.projected_voxels > 0u);
    assert(stats.valid_depth_samples > 0u);
    assert(stats.updated_voxels > 0u);
    total_updates += stats.updated_voxels;
  }
  assert(total_valid_pixels > 0u);
  assert(total_updates > 0u);

  EsdfVolume esdf(grid);
  const EsdfCalculatorEuclidean esdf_calculator;
  const EsdfEuclideanStats esdf_stats = esdf_calculator.calculate(tsdf, &esdf);
  assert(esdf_stats.valid_voxels > 0u);
  const Surface surface = MarchingCubesReference().extract(tsdf);
  assert(surface.triangleCount() > 0u);

  const FieldSnapshot baseline(tsdf, esdf, surface);
  FieldProductMetadata metadata = baseline.metadata();
  metadata.source_frame_id = "canonical_four_camera_rig";
  metadata.sequence = 4u;
  metadata.timestamp_nanoseconds = 1000000003u;
  const FieldSnapshot snapshot(tsdf, esdf, surface, metadata);
  assert(snapshot.grid().frameId() == "base_link");
  assert(snapshot.metadata().source_frame_id == "canonical_four_camera_rig");
  assert(snapshot.metadata().grid_frame_id == "base_link");
  assert(snapshot.voxelCount() == 72000u);
  assert(snapshot.surfaceTriangleCount() == surface.triangleCount());

  std::cout << "Wave 19 canonical synthetic gate passed; grid " << grid.nx() << "x" << grid.ny()
            << "x" << grid.nz() << ", valid pixels " << total_valid_pixels << ", updates "
            << total_updates << ", ESDF valid " << esdf_stats.valid_voxels << ", surface triangles "
            << surface.triangleCount() << "\n";
  return 0;
}
