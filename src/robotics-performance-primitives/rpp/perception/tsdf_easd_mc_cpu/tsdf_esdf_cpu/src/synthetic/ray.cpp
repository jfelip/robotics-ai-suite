// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <tsdf_esdf/synthetic/ray.hpp>

namespace tsdf_esdf
{
namespace synthetic
{

Ray::Ray(const Eigen::Vector3f & origin_base, const Eigen::Vector3f & direction_base)
: origin_base_(origin_base), direction_base_(direction_base)
{
}

RayHit::RayHit()
: valid_(false),
  ray_parameter_m_(0.0f),
  point_base_(Eigen::Vector3f::Zero()),
  normal_base_(Eigen::Vector3f::Zero())
{
}

RayHit::RayHit(
  float ray_parameter_m, const Eigen::Vector3f & point_base, const Eigen::Vector3f & normal_base)
: valid_(true),
  ray_parameter_m_(ray_parameter_m),
  point_base_(point_base),
  normal_base_(normal_base)
{
}

}  // namespace synthetic
}  // namespace tsdf_esdf
