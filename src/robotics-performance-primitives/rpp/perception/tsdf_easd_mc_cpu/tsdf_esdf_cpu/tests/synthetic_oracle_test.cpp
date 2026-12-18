// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <Eigen/Geometry>
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <tsdf_esdf/input/camera_model.hpp>
#include <tsdf_esdf/synthetic/depth_generator.hpp>
#include <tsdf_esdf/synthetic/ground_truth_field.hpp>
#include <tsdf_esdf/synthetic/scene.hpp>
#include <tsdf_esdf/synthetic/sphere.hpp>

namespace
{

float independentSphereRoot(
  const tsdf_esdf::synthetic::Ray & ray, const Eigen::Vector3f & center, float radius)
{
  const Eigen::Vector3f offset = ray.origin() - center;
  const float a = ray.direction().dot(ray.direction());
  const float b = 2.0f * offset.dot(ray.direction());
  const float c = offset.dot(offset) - radius * radius;
  const float discriminant = b * b - 4.0f * a * c;
  if (discriminant < 0.0f) {
    return std::numeric_limits<float>::infinity();
  }
  const float root = std::sqrt(std::max(0.0f, discriminant));
  const float t0 = (-b - root) / (2.0f * a);
  const float t1 = (-b + root) / (2.0f * a);
  float result = std::numeric_limits<float>::infinity();
  if (t0 > 1e-6f) {
    result = t0;
  }
  if (t1 > 1e-6f && t1 < result) {
    result = t1;
  }
  return result;
}

std::uint64_t imageHash(const tsdf_esdf::DepthImage & image)
{
  std::uint64_t hash = 1469598103934665603ull;
  for (std::size_t i = 0; i < image.size(); ++i) {
    hash ^= static_cast<std::uint64_t>(image.data()[i]);
    hash *= 1099511628211ull;
  }
  return hash;
}

}  // namespace

int main()
{
  using namespace tsdf_esdf;
  using namespace tsdf_esdf::synthetic;

  const Sphere sphere(Eigen::Vector3f(0.0f, 0.0f, 2.0f), 0.5f);
  SyntheticScene scene;
  scene.addSphere(sphere);
  assert(scene.sphereCount() == 1u);
  const GroundTruthField truth(scene);
  assert(truth.occupied(Eigen::Vector3f(0.0f, 0.0f, 2.0f)));
  assert(!truth.occupied(Eigen::Vector3f(0.0f, 0.0f, 3.0f)));
  assert(std::fabs(truth.signedDistance(Eigen::Vector3f(0.0f, 0.0f, 2.5f))) < 1e-6f);

  const Transform camera_pose = Transform::identity();
  const CameraModel camera(640, 360, 80.0f, 80.0f, 319.5f, 179.5f, camera_pose);
  const Ray center_ray(camera.rayOriginBase(), camera.rayDirectionBase(319.5f, 179.5f));
  const float expected_center_t =
    independentSphereRoot(center_ray, sphere.center(), sphere.radius());
  RayHit center_hit;
  assert(sphere.intersect(center_ray, &center_hit));
  assert(std::fabs(center_hit.rayParameter() - expected_center_t) < 1e-5f);
  assert(std::fabs(sphere.signedDistance(center_hit.point())) < 1e-5f);
  assert(std::fabs(center_hit.normal().z() + 1.0f) < 1e-5f);

  const Ray miss(Eigen::Vector3f::Zero(), Eigen::Vector3f(2.0f, 0.0f, 1.0f));
  RayHit miss_hit;
  assert(!sphere.intersect(miss, &miss_hit));
  const Ray tangent(Eigen::Vector3f(0.5f, 0.0f, 0.0f), Eigen::Vector3f(0.0f, 0.0f, 1.0f));
  assert(sphere.intersect(tangent, &miss_hit));
  assert(std::fabs(miss_hit.point().x() - 0.5f) < 1e-5f);

  const DepthGenerator generator(camera, scene, 0.001f, 0.1f, 5.0f);
  const DepthImage image = generator.generate();
  assert(image.width() == 640 && image.height() == 360);
  assert(image.at(319, 179) == 1500u);
  assert(image.valid(319, 179));
  assert(!image.valid(0, 0));
  const Eigen::Vector3f off_axis_ray_direction = camera.rayDirectionOptical(329.5f, 179.5f);
  const Ray off_axis_ray(camera.rayOriginBase(), camera.rayDirectionBase(329.5f, 179.5f));
  const float off_axis_t = independentSphereRoot(off_axis_ray, sphere.center(), sphere.radius());
  assert(std::isfinite(off_axis_t));
  const Eigen::Vector3f off_axis_point =
    off_axis_ray.origin() + off_axis_t * off_axis_ray.direction();
  const float expected_axial = camera.opticalToBase().inverse().transformPoint(off_axis_point).z();
  assert(image.valid(329, 179));
  assert(std::fabs(image.depthMeters(329, 179) - expected_axial) <= 0.001f);
  assert(std::fabs(expected_axial - off_axis_t * off_axis_ray_direction.z()) < 1e-5f);

  const DepthImage repeat = generator.generate();
  assert(imageHash(image) == imageHash(repeat));
  const std::uint64_t canonical_hash = imageHash(image);
  assert(canonical_hash == 6377792731482720047ull);

  // Mutation checks: these intentionally model common convention failures and
  // must not agree with the canonical axial-depth fixture.
  const float wrong_euclidean_depth = off_axis_point.norm();
  assert(std::fabs(wrong_euclidean_depth - expected_axial) > 0.001f);
  assert(
    std::fabs(
      -truth.signedDistance(Eigen::Vector3f(0.0f, 0.0f, 2.75f)) -
      truth.signedDistance(Eigen::Vector3f(0.0f, 0.0f, 2.75f))) > 0.1f);
  assert(camera.rayDirectionOptical(15.5f, 10.5f).y() < 0.0f);

  SyntheticScene occluded_scene;
  occluded_scene.addSphere(Sphere(Eigen::Vector3f(0.0f, 0.0f, 1.5f), 0.2f));
  occluded_scene.addSphere(Sphere(Eigen::Vector3f(0.0f, 0.0f, 2.5f), 0.2f));
  const DepthImage occluded_image =
    DepthGenerator(camera, occluded_scene, 0.001f, 0.1f, 5.0f).generate();
  assert(occluded_image.at(319, 179) == 1300u);
  assert(occluded_image.at(319, 179) != 2300u);

  for (int camera_index = 0; camera_index < 4; ++camera_index) {
    Eigen::Isometry3f pose = Eigen::Isometry3f::Identity();
    pose.translation() = Eigen::Vector3f(
      (camera_index & 1) == 0 ? -0.25f : 0.25f, (camera_index & 2) == 0 ? -0.25f : 0.25f, 0.0f);
    const CameraModel fixed_camera(640, 360, 80.0f, 80.0f, 319.5f, 179.5f, Transform(pose));
    const DepthImage fixed_image =
      DepthGenerator(fixed_camera, scene, 0.001f, 0.1f, 5.0f).generate();
    bool has_valid_depth = false;
    for (int v = 0; v < fixed_image.height(); ++v) {
      for (int u = 0; u < fixed_image.width(); ++u) {
        has_valid_depth = has_valid_depth || fixed_image.valid(u, v);
      }
    }
    assert(has_valid_depth);
  }

  std::cout << "Wave 2 synthetic oracle tests passed; canonical hash " << canonical_hash << "\n";
  return 0;
}
