// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <tsdf_esdf/synthetic/ground_truth_field.hpp>

namespace tsdf_esdf
{
namespace synthetic
{

float GroundTruthField::signedDistance(const Eigen::Vector3f & point_base) const
{
  return scene_.signedDistance(point_base);
}

Eigen::Vector3f GroundTruthField::normalAt(const Eigen::Vector3f & point_base) const
{
  return scene_.normalAt(point_base);
}

bool GroundTruthField::occupied(const Eigen::Vector3f & point_base) const
{
  return signedDistance(point_base) < 0.0f;
}

}  // namespace synthetic
}  // namespace tsdf_esdf
