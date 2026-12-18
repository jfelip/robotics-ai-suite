// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <iostream>
#include <memory>
#include <rclcpp/rclcpp.hpp>

#include "semantic_vision_core/status.h"
#include "semantic_vision_ros/vision_infer_node.h"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  std::shared_ptr<semantic_vision::VisionInferNode> node;
  const semantic_vision::Status status =
    semantic_vision::VisionInferNode::create(rclcpp::NodeOptions(), node);
  if (!status.is_ok()) {
    std::cerr << status.message() << '\n';
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2U);
  executor.add_node(node);
  executor.spin();
  executor.remove_node(node);
  rclcpp::shutdown();
  return 0;
}
