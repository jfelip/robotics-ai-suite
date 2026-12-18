// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_SYNTHETIC_SCENE_HPP
#define TSDF_ESDF_SYNTHETIC_SCENE_HPP

#include <Eigen/Core>
#include <cstddef>
#include <tsdf_esdf/synthetic/ray.hpp>
#include <tsdf_esdf/synthetic/sphere.hpp>
#include <vector>

namespace tsdf_esdf
{
namespace synthetic
{

class SyntheticScene
{
public:
  void addSphere(const Sphere & sphere);
  std::size_t sphereCount() const { return spheres_.size(); }
  bool intersectNearest(const Ray & ray, RayHit * hit) const;
  float signedDistance(const Eigen::Vector3f & point_base) const;
  Eigen::Vector3f normalAt(const Eigen::Vector3f & point_base) const;

private:
  std::vector<Sphere> spheres_;
};

}  // namespace synthetic
}  // namespace tsdf_esdf

#endif
