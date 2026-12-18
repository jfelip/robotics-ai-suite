// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <tsdf_esdf/synthetic/sphere.hpp>

namespace tsdf_esdf
{
namespace synthetic
{

Sphere::Sphere(const Eigen::Vector3f & center_base, float radius_m)
: center_base_(center_base), radius_m_(radius_m)
{
  if (!(radius_m > 0.0f)) {
    throw std::invalid_argument("Sphere radius must be positive");
  }
}

float Sphere::signedDistance(const Eigen::Vector3f & point_base) const
{
  return (point_base - center_base_).norm() - radius_m_;
}

Eigen::Vector3f Sphere::normalAt(const Eigen::Vector3f & point_base) const
{
  const Eigen::Vector3f offset = point_base - center_base_;
  const float norm = offset.norm();
  if (!(norm > 0.0f)) {
    return Eigen::Vector3f::Zero();
  }
  return offset / norm;
}

bool Sphere::intersect(const Ray & ray, RayHit * hit) const
{
  if (hit == NULL) {
    return false;
  }
  const Eigen::Vector3f offset = ray.origin() - center_base_;
  const float a = ray.direction().dot(ray.direction());
  if (!(a > 0.0f)) {
    return false;
  }
  const float b = 2.0f * offset.dot(ray.direction());
  const float c = offset.dot(offset) - radius_m_ * radius_m_;
  const float discriminant = b * b - 4.0f * a * c;
  if (discriminant < 0.0f) {
    return false;
  }
  const float root = std::sqrt(std::max(0.0f, discriminant));
  const float denominator = 2.0f * a;
  const float t0 = (-b - root) / denominator;
  const float t1 = (-b + root) / denominator;
  const float epsilon = 1e-6f;
  float t = std::numeric_limits<float>::infinity();
  if (t0 > epsilon) {
    t = t0;
  }
  if (t1 > epsilon && t1 < t) {
    t = t1;
  }
  if (!std::isfinite(t)) {
    return false;
  }
  const Eigen::Vector3f point = ray.origin() + t * ray.direction();
  *hit = RayHit(t, point, normalAt(point));
  return true;
}

}  // namespace synthetic
}  // namespace tsdf_esdf
