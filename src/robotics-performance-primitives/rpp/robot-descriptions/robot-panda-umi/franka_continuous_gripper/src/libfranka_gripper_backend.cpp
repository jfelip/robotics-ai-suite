// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "franka_continuous_gripper/libfranka_gripper_backend.hpp"

#include <utility>

namespace franka_continuous_gripper {

LibfrankaGripperBackend::LibfrankaGripperBackend(const std::string& robot_ip)
    : robot_ip_(robot_ip), gripper_(std::make_shared<franka::Gripper>(robot_ip)) {}

std::shared_ptr<franka::Gripper> LibfrankaGripperBackend::gripper() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return gripper_;
}

bool LibfrankaGripperBackend::homing() {
  return gripper()->homing();
}

bool LibfrankaGripperBackend::move(double width, double speed) {
  return gripper()->move(width, speed);
}

bool LibfrankaGripperBackend::grasp(double width,
                                    double speed,
                                    double force,
                                    double epsilon_inner,
                                    double epsilon_outer) {
  return gripper()->grasp(width, speed, force, epsilon_inner, epsilon_outer);
}

bool LibfrankaGripperBackend::stop() {
  return gripper()->stop();
}

GripperBackendState LibfrankaGripperBackend::readOnce() {
  const auto state = gripper()->readOnce();
  return GripperBackendState{state.width, state.max_width, state.is_grasped};
}

bool LibfrankaGripperBackend::reconnect() {
  try {
    auto fresh = std::make_shared<franka::Gripper>(robot_ip_);
    std::lock_guard<std::mutex> lock(mutex_);
    gripper_ = std::move(fresh);
    return true;
  } catch (const std::exception&) {
    return false;
  }
}

}  // namespace franka_continuous_gripper