// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_SYNTHETIC_GROUND_TRUTH_FIELD_HPP
#define TSDF_ESDF_SYNTHETIC_GROUND_TRUTH_FIELD_HPP

#include <Eigen/Core>
#include <tsdf_esdf/synthetic/scene.hpp>

namespace tsdf_esdf
{
namespace synthetic
{

class GroundTruthField
{
public:
  explicit GroundTruthField(const SyntheticScene & scene) : scene_(scene) {}

  float signedDistance(const Eigen::Vector3f & point_base) const;
  Eigen::Vector3f normalAt(const Eigen::Vector3f & point_base) const;
  bool occupied(const Eigen::Vector3f & point_base) const;

private:
  const SyntheticScene & scene_;
};

}  // namespace synthetic
}  // namespace tsdf_esdf

#endif
