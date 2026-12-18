// SPDX-FileCopyrightText: (C) 2026 Intel Corporation
//
// SPDX-License-Identifier: Apache-2.0

// Republish sensor_msgs/Image topics on the neutral SHM transport so SHM-only
// consumers can run on simulated, replayed or test cameras. An input
// "<base>/image_raw" is published on "<base>/shm/{region,frame}".

#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rpp_camera_shm/shm_frame_publisher.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace
{

std::string shm_base_topic(std::string topic)
{
  const std::string suffix = "/image_raw";
  if (topic.size() >= suffix.size() &&
    topic.compare(topic.size() - suffix.size(), suffix.size(), suffix) == 0)
  {
    topic.erase(topic.size() - suffix.size());
  }
  return topic;
}

}  // namespace

class ImageToShmBridge : public rclcpp::Node
{
public:
  ImageToShmBridge()
  : Node("image_to_shm_bridge")
  {
    const auto input_topics = declare_parameter<std::vector<std::string>>(
      "input_topics", std::vector<std::string>{});
    const auto n_slots = declare_parameter<std::int64_t>("n_slots", 4);
    if (input_topics.empty() || n_slots <= 0) {
      throw std::invalid_argument("input_topics must be non-empty and n_slots positive");
    }
    for (const auto & topic : input_topics) {
      auto publisher = std::make_shared<rpp_camera_shm::ShmFramePublisher>(
        this, shm_base_topic(topic), static_cast<std::uint32_t>(n_slots));
      subscriptions_.push_back(create_subscription<sensor_msgs::msg::Image>(
          topic, rclcpp::SensorDataQoS(),
          [this, topic, publisher](sensor_msgs::msg::Image::ConstSharedPtr image) {
            try {
              publisher->publish(*image);
            } catch (const std::exception & error) {
              RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 5000, "%s: %s", topic.c_str(), error.what());
            }
          }));
      publishers_.push_back(publisher);
    }
    RCLCPP_INFO(get_logger(), "bridging %zu image topics to SHM", input_topics.size());
  }

private:
  std::vector<std::shared_ptr<rpp_camera_shm::ShmFramePublisher>> publishers_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr> subscriptions_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ImageToShmBridge>());
  rclcpp::shutdown();
  return 0;
}
