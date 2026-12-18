// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_GEOMETRY_TRANSFORM_HPP
#define TSDF_ESDF_GEOMETRY_TRANSFORM_HPP

#include <Eigen/Geometry>

namespace tsdf_esdf
{

class Transform
{
public:
  Transform();
  explicit Transform(const Eigen::Isometry3f & isometry);

  static Transform identity();
  const Eigen::Isometry3f & isometry() const { return isometry_; }
  Eigen::Vector3f transformPoint(const Eigen::Vector3f & point) const;
  Transform inverse() const;

private:
  Eigen::Isometry3f isometry_;
};

}  // namespace tsdf_esdf

#endif
