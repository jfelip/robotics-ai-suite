// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_SYNTHETIC_RAY_HPP
#define TSDF_ESDF_SYNTHETIC_RAY_HPP

#include <Eigen/Core>

namespace tsdf_esdf
{
namespace synthetic
{

class Ray
{
public:
  Ray(const Eigen::Vector3f & origin_base, const Eigen::Vector3f & direction_base);

  const Eigen::Vector3f & origin() const { return origin_base_; }
  const Eigen::Vector3f & direction() const { return direction_base_; }

private:
  Eigen::Vector3f origin_base_;
  Eigen::Vector3f direction_base_;
};

class RayHit
{
public:
  RayHit();
  RayHit(
    float ray_parameter_m, const Eigen::Vector3f & point_base, const Eigen::Vector3f & normal_base);

  bool valid() const { return valid_; }
  float rayParameter() const { return ray_parameter_m_; }
  const Eigen::Vector3f & point() const { return point_base_; }
  const Eigen::Vector3f & normal() const { return normal_base_; }

private:
  bool valid_;
  float ray_parameter_m_;
  Eigen::Vector3f point_base_;
  Eigen::Vector3f normal_base_;
};

}  // namespace synthetic
}  // namespace tsdf_esdf

#endif
