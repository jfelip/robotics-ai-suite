// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <memory>
#include <mutex>
#include <string>

#include <franka/gripper.h>

#include "franka_continuous_gripper/gripper_backend.hpp"

namespace franka_continuous_gripper {

class LibfrankaGripperBackend : public GripperBackend {
 public:
  explicit LibfrankaGripperBackend(const std::string& robot_ip);

  bool homing() override;
  bool move(double width, double speed) override;
  bool grasp(double width,
             double speed,
             double force,
             double epsilon_inner,
             double epsilon_outer) override;
  bool stop() override;
  GripperBackendState readOnce() override;
  bool reconnect() override;

 private:
  // The connection is swapped atomically on reconnect; callers hold their own
  // reference for the duration of a blocking libfranka call.
  std::shared_ptr<franka::Gripper> gripper() const;

  std::string robot_ip_;
  mutable std::mutex mutex_;
  std::shared_ptr<franka::Gripper> gripper_;
};

}  // namespace franka_continuous_gripper