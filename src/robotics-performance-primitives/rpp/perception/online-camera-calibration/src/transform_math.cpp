// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "online_camera_calibration/transform_math.hpp"

#include <stdexcept>

namespace online_camera_calibration
{

Eigen::Isometry3d to_isometry(const RigidTransform & transform)
{
  if (
    !transform.translation.allFinite() || !transform.rotation.coeffs().allFinite() ||
    transform.rotation.norm() < 1e-12) {
    throw std::invalid_argument("rigid transform is not finite");
  }
  Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
  result.translation() = transform.translation;
  result.linear() = transform.rotation.normalized().toRotationMatrix();
  return result;
}

Eigen::Isometry3d compose_base_camera_link(
  const RigidTransform & T_base_tag, const Eigen::Isometry3d & T_optical_tag,
  const Eigen::Isometry3d & T_link_optical)
{
  return to_isometry(T_base_tag) * T_optical_tag.inverse() * T_link_optical.inverse();
}

PoseDifference pose_difference(const Eigen::Isometry3d & a, const Eigen::Isometry3d & b)
{
  const Eigen::Quaterniond rotation_a(a.linear());
  Eigen::Quaterniond rotation_b(b.linear());
  if (rotation_a.dot(rotation_b) < 0.0) {
    rotation_b.coeffs() *= -1.0;
  }
  return {
    (a.translation() - b.translation()).norm(),
    Eigen::AngleAxisd(rotation_a.conjugate() * rotation_b).angle()};
}

bool within(const PoseDifference & difference, double translation_m, double rotation_rad)
{
  return difference.translation_m < translation_m && difference.rotation_rad < rotation_rad;
}

}  // namespace online_camera_calibration
