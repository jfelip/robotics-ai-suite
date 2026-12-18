// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <chrono>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace policy_execution_guardrails {

inline double SteadySeconds(const std::chrono::steady_clock::time_point time) {
  return std::chrono::duration<double>(time.time_since_epoch()).count();
}

inline const char *BoolString(const bool value) {
  return value ? "true" : "false";
}

// Position followed by an (x, y, z, w) quaternion.
inline Eigen::VectorXd MatrixToPoseXyzw(const Eigen::Matrix4d &transform) {
  Eigen::Quaterniond rotation(transform.block<3, 3>(0, 0));
  Eigen::VectorXd pose(7);
  pose.head<3>() = transform.block<3, 1>(0, 3);
  pose[3] = rotation.x();
  pose[4] = rotation.y();
  pose[5] = rotation.z();
  pose[6] = rotation.w();
  return pose;
}

} // namespace policy_execution_guardrails
