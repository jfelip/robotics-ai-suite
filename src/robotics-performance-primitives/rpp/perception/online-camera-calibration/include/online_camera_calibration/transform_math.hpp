// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <Eigen/Geometry>

#include "online_camera_calibration/configuration.hpp"

namespace online_camera_calibration
{

Eigen::Isometry3d to_isometry(const RigidTransform & transform);

/// T_base_link = T_base_tag * inverse(T_optical_tag) * inverse(T_link_optical).
Eigen::Isometry3d compose_base_camera_link(
  const RigidTransform & T_base_tag, const Eigen::Isometry3d & T_optical_tag,
  const Eigen::Isometry3d & T_link_optical);

struct PoseDifference
{
  double translation_m{0.0};
  double rotation_rad{0.0};
};

/// Translation distance and rotation angle between two poses.
PoseDifference pose_difference(const Eigen::Isometry3d & a, const Eigen::Isometry3d & b);

/// True when both components are below their thresholds.
bool within(const PoseDifference & difference, double translation_m, double rotation_rad);

}  // namespace online_camera_calibration
