// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <chrono>
#include <iostream>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <rpp_camera_msgs/msg/shared_memory_frame.hpp>
#include <rpp_camera_msgs/msg/shared_memory_region.hpp>

#include "rpp_camera_shm/shared_memory_region.hpp"

int main(int argc, char** argv) {
  if (argc != 2) {
    std::cerr << "Expected socket directory\n";
    return 2;
  }
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("shm_test_producer");
  const auto generation =
      std::chrono::steady_clock::now().time_since_epoch().count();
  rpp_camera_shm::SharedMemoryRegion ring(
      {"/test_camera/color/" + std::to_string(generation), 4, 32, argv[1]},
      node->get_logger());
  if (!ring.allocate()) {
    return 1;
  }
  for (uint32_t slot = 0; slot < ring.n_slots(); ++slot) {
    std::memset(ring.slot_ptr(slot), 17 + slot, ring.slot_size());
  }
  auto descriptors =
      node->create_publisher<rpp_camera_msgs::msg::SharedMemoryRegion>(
          "/test_camera/color/shm/region",
          rclcpp::QoS(1).reliable().transient_local());
  auto frames = node->create_publisher<rpp_camera_msgs::msg::SharedMemoryFrame>(
      "/test_camera/color/shm/frame", rclcpp::QoS(2).best_effort());
  rpp_camera_msgs::msg::SharedMemoryRegion descriptor;
  descriptor.header.frame_id = "test_camera_color_optical_frame";
  descriptor.region_id = ring.region_id();
  descriptor.socket_path = ring.socket_path();
  descriptor.n_slots = ring.n_slots();
  descriptor.slot_size = ring.slot_size();
  descriptor.width = 3;
  descriptor.height = 2;
  descriptor.stride = 16;
  descriptor.pixel_format = "bgra8";
  descriptors->publish(descriptor);
  uint32_t sequence = 0;
  auto timer = node->create_wall_timer(std::chrono::milliseconds(30), [&] {
    rpp_camera_msgs::msg::SharedMemoryFrame frame;
    frame.header.frame_id = descriptor.header.frame_id;
    frame.header.stamp = node->now();
    frame.hw_stamp = frame.header.stamp;
    frame.region_id = ring.region_id();
    frame.frame_seq = sequence++;
    frame.slot_index = frame.frame_seq % ring.n_slots();
    frames->publish(frame);
  });
  std::cout << "ready" << std::endl;
  rclcpp::spin(node);
  rclcpp::shutdown();
}
