// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rpp_camera_shm/shm_frame_publisher.hpp"
#include "rpp_camera_shm/shm_frame_subscriber.hpp"
#include "sensor_msgs/msg/image.hpp"

using namespace std::chrono_literals;

namespace
{

sensor_msgs::msg::Image make_image(std::uint8_t value)
{
  sensor_msgs::msg::Image image;
  image.width = 8;
  image.height = 4;
  image.encoding = "mono8";
  image.step = 8;
  image.data.assign(32, value);
  return image;
}

}  // namespace

TEST(ShmFramePublisher, DeliversUniformFramesToNeutralSubscriber)
{
  rclcpp::init(0, nullptr);
  {
    auto node = std::make_shared<rclcpp::Node>("shm_publisher_test");
    rpp_camera_shm::ShmFramePublisher publisher(node.get(), "/test_pub/color", 4);

    // Each entry is (first pixel value, whether every pixel of the slot matched it).
    std::vector<std::pair<std::uint8_t, bool>> received;
    rpp_camera_shm::ShmFrameSubscriber subscriber(
      node.get(), "/test_pub/color/shm/region", "/test_pub/color/shm/frame",
      [&received](
        const rpp_camera_msgs::msg::SharedMemoryFrame &,
        const rpp_camera_shm::ShmFrameView & view) {
        const std::uint8_t first = view.data[0];
        const bool uniform = std::all_of(
          view.data, view.data + view.size, [first](std::uint8_t b) {return b == first;});
        received.emplace_back(first, uniform);
      });

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    auto spin_until = [&executor](const auto & predicate) {
        const auto deadline = std::chrono::steady_clock::now() + 5s;
        while (!predicate() && std::chrono::steady_clock::now() < deadline) {
          executor.spin_some(20ms);
        }
        return predicate();
      };

    // Frames sent before the consumer has the region are dropped, so keep publishing
    // until the first one arrives.
    std::uint8_t value = 0;
    ASSERT_TRUE(spin_until([&] {
      publisher.publish(make_image(++value));
      return !received.empty();
    }));

    for (const std::uint8_t next : {100, 101, 102}) {
      publisher.publish(make_image(static_cast<std::uint8_t>(next)));
    }
    ASSERT_TRUE(spin_until([&] {
      return std::any_of(received.begin(), received.end(), [](const auto & frame) {
        return frame.first == 102;
      });
    }));
    for (const auto & [first, uniform] : received) {
      EXPECT_TRUE(uniform) << "slot with first pixel " << static_cast<int>(first)
                           << " is not uniform";
    }
    executor.remove_node(node);
  }
  rclcpp::shutdown();
}

TEST(ShmFramePublisher, RejectsUnsupportedAndMalformedImages)
{
  rclcpp::init(0, nullptr);
  {
    auto node = std::make_shared<rclcpp::Node>("shm_publisher_reject_test");
    rpp_camera_shm::ShmFramePublisher publisher(node.get(), "/test_pub/reject", 4);

    auto unsupported = make_image(1);
    unsupported.encoding = "yuv422";
    EXPECT_THROW(publisher.publish(unsupported), std::invalid_argument);

    auto short_rows = make_image(1);
    short_rows.step = 4;
    EXPECT_THROW(publisher.publish(short_rows), std::invalid_argument);
  }
  rclcpp::shutdown();
}
