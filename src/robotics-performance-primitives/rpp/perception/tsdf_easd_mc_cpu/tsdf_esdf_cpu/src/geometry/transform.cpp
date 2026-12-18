// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <cmath>
#include <stdexcept>
#include <tsdf_esdf/geometry/transform.hpp>

namespace tsdf_esdf
{

Transform::Transform() : isometry_(Eigen::Isometry3f::Identity()) {}

Transform::Transform(const Eigen::Isometry3f & isometry) : isometry_(isometry)
{
  const Eigen::Matrix3f rotation = isometry.linear();
  const Eigen::Matrix3f rotation_error =
    rotation.transpose() * rotation - Eigen::Matrix3f::Identity();
  if (
    !isometry.matrix().allFinite() || rotation_error.cwiseAbs().maxCoeff() > 1e-4f ||
    !std::isfinite(rotation.determinant()) || rotation.determinant() <= 0.0f) {
    throw std::invalid_argument("Transform must contain a finite rigid pose");
  }
}

Transform Transform::identity() { return Transform(); }

Eigen::Vector3f Transform::transformPoint(const Eigen::Vector3f & point) const
{
  return isometry_ * point;
}

Transform Transform::inverse() const { return Transform(isometry_.inverse()); }

}  // namespace tsdf_esdf
