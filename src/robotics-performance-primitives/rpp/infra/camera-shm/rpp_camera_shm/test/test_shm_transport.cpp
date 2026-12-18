// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <rosidl_runtime_cpp/traits.hpp>
#include <thread>

#include "rpp_camera_shm/shared_memory_region.hpp"
#include "rpp_camera_shm/shm_frame_subscriber.hpp"

using namespace std::chrono_literals;

TEST(CameraShm, NeutralTypeIdentity) {
  EXPECT_STREQ(
      rosidl_generator_traits::name<rpp_camera_msgs::msg::SharedMemoryFrame>(),
      "rpp_camera_msgs/msg/SharedMemoryFrame");
  EXPECT_STREQ(
      rosidl_generator_traits::name<rpp_camera_msgs::msg::SharedMemoryRegion>(),
      "rpp_camera_msgs/msg/SharedMemoryRegion");
}

TEST(CameraShm, InvalidGeometryIsRejected) {
  rpp_camera_shm::SharedMemoryRegion region({"/invalid", 0, 0, ""},
                                            rclcpp::get_logger("test"));
  EXPECT_FALSE(region.allocate());
}

TEST(CameraShm, LateSubscriberReconnectAndSlotLease) {
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("neutral_transport_test");
  char directory[] = "/tmp/camera-shm-test-XXXXXX";
  ASSERT_NE(mkdtemp(directory), nullptr);
  {
    auto descriptor =
        node->create_publisher<rpp_camera_msgs::msg::SharedMemoryRegion>(
            "/test_camera/color/shm/region",
            rclcpp::QoS(1).reliable().transient_local());
    auto frames =
        node->create_publisher<rpp_camera_msgs::msg::SharedMemoryFrame>(
            "/test_camera/color/shm/frame", rclcpp::QoS(2).best_effort());
    int received = 0;
    rpp_camera_msgs::msg::SharedMemoryFrame last;
    std::unique_ptr<rpp_camera_shm::ShmFrameSubscriber> subscriber;
    for (int generation = 1; generation <= 2; ++generation) {
      rpp_camera_shm::SharedMemoryRegion ring(
          {"/test_camera/color/" + std::to_string(generation), 4, 32,
           directory},
          node->get_logger());
      ASSERT_TRUE(ring.allocate());
      const auto first = ring.next_write_slot();
      auto lease = ring.acquire_lease(first);
      ring.commit_write();
      for (int index = 0; index < 8; ++index) {
        const auto slot = ring.next_write_slot();
        EXPECT_NE(slot, first);
        std::memset(ring.slot_ptr(slot), generation, 32);
        ring.commit_write();
      }
      lease.reset();
      const auto slot = ring.next_write_slot();
      std::memset(ring.slot_ptr(slot), generation, 32);
      ring.commit_write();
      rpp_camera_msgs::msg::SharedMemoryRegion region;
      region.region_id = ring.region_id();
      region.socket_path = ring.socket_path();
      region.n_slots = ring.n_slots();
      region.slot_size = ring.slot_size();
      region.width = 3;
      region.height = 2;
      region.stride = 16;
      region.pixel_format = "bgra8";
      descriptor->publish(region);
      if (!subscriber) {
        subscriber = std::make_unique<rpp_camera_shm::ShmFrameSubscriber>(
            node.get(), "/test_camera/color/shm/region",
            "/test_camera/color/shm/frame",
            [&](const auto& message, const rpp_camera_shm::ShmFrameView& view) {
              EXPECT_EQ(view.width, 3U);
              EXPECT_EQ(view.height, 2U);
              EXPECT_EQ(view.stride, 16U);
              EXPECT_EQ(view.size, 32U);
              EXPECT_EQ(view.pixel_format, "bgra8");
              EXPECT_EQ(view.data[0], generation);
              EXPECT_EQ(view.data[16], generation);
              last = message;
              ++received;
            });
      }
      rpp_camera_msgs::msg::SharedMemoryFrame frame;
      frame.region_id = region.region_id;
      frame.slot_index = slot;
      frame.frame_seq = 42;
      const auto deadline = std::chrono::steady_clock::now() + 5s;
      const int before = received;
      while (received == before &&
             std::chrono::steady_clock::now() < deadline) {
        frame.header.stamp = node->now();
        frames->publish(frame);
        rclcpp::spin_some(node);
        std::this_thread::sleep_for(10ms);
      }
      ASSERT_GT(received, before);
      EXPECT_EQ(last.region_id, region.region_id);
      EXPECT_EQ(last.slot_index, slot);
      // Drain valid notifications before testing stale and out-of-range frames.
      for (int index = 0; index < 10; ++index) {
        rclcpp::spin_some(node);
        std::this_thread::sleep_for(10ms);
      }
      const int valid = received;
      frame.region_id = "old-generation";
      frames->publish(frame);
      frame.region_id = region.region_id;
      frame.slot_index = region.n_slots;
      frames->publish(frame);
      for (int index = 0; index < 10; ++index) {
        rclcpp::spin_some(node);
        std::this_thread::sleep_for(10ms);
      }
      EXPECT_EQ(received, valid);
    }
  }
  EXPECT_TRUE(std::filesystem::is_empty(directory));
  std::filesystem::remove(directory);
  node.reset();
  rclcpp::shutdown();
}
