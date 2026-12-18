// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <cmath>
#include <limits>
#include <tsdf_esdf/synthetic/scene.hpp>

namespace tsdf_esdf
{
namespace synthetic
{

void SyntheticScene::addSphere(const Sphere & sphere) { spheres_.push_back(sphere); }

bool SyntheticScene::intersectNearest(const Ray & ray, RayHit * hit) const
{
  if (hit == NULL) {
    return false;
  }
  bool found = false;
  float nearest = std::numeric_limits<float>::infinity();
  for (std::size_t i = 0; i < spheres_.size(); ++i) {
    RayHit candidate;
    if (spheres_[i].intersect(ray, &candidate) && candidate.rayParameter() < nearest) {
      nearest = candidate.rayParameter();
      *hit = candidate;
      found = true;
    }
  }
  return found;
}

float SyntheticScene::signedDistance(const Eigen::Vector3f & point_base) const
{
  float distance = std::numeric_limits<float>::infinity();
  for (std::size_t i = 0; i < spheres_.size(); ++i) {
    distance = std::min(distance, spheres_[i].signedDistance(point_base));
  }
  return distance;
}

Eigen::Vector3f SyntheticScene::normalAt(const Eigen::Vector3f & point_base) const
{
  float best_abs_distance = std::numeric_limits<float>::infinity();
  Eigen::Vector3f normal = Eigen::Vector3f::Zero();
  for (std::size_t i = 0; i < spheres_.size(); ++i) {
    const float distance = std::fabs(spheres_[i].signedDistance(point_base));
    if (distance < best_abs_distance) {
      best_abs_distance = distance;
      normal = spheres_[i].normalAt(point_base);
    }
  }
  return normal;
}

}  // namespace synthetic
}  // namespace tsdf_esdf
