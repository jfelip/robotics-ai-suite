// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_SYNTHETIC_SPHERE_HPP
#define TSDF_ESDF_SYNTHETIC_SPHERE_HPP

#include <Eigen/Core>
#include <tsdf_esdf/synthetic/ray.hpp>

namespace tsdf_esdf
{
namespace synthetic
{

class Sphere
{
public:
  Sphere(const Eigen::Vector3f & center_base, float radius_m);

  const Eigen::Vector3f & center() const { return center_base_; }
  float radius() const { return radius_m_; }
  float signedDistance(const Eigen::Vector3f & point_base) const;
  Eigen::Vector3f normalAt(const Eigen::Vector3f & point_base) const;
  bool intersect(const Ray & ray, RayHit * hit) const;

private:
  Eigen::Vector3f center_base_;
  float radius_m_;
};

}  // namespace synthetic
}  // namespace tsdf_esdf

#endif
