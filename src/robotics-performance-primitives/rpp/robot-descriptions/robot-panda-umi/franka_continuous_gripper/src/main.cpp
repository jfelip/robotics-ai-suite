// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "franka_continuous_gripper/franka_gripper_controller_node.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<franka_continuous_gripper::FrankaGripperControllerNode>());
  } catch (const std::exception& exception) {
    RCLCPP_FATAL(rclcpp::get_logger("franka_continuous_gripper"), "%s", exception.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}