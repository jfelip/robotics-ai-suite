// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <robot_geometry_mask_msgs/msg/dense_robot_mask.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <stdexcept>
#include <string>
#include <visualization_msgs/msg/marker.hpp>

#include "rpp_robot_geometry_mask/mask_point_cloud_conversion.hpp"

namespace rpp_robot_geometry_mask
{

class RobotGeometryMaskVisualizer : public rclcpp::Node
{
public:
  RobotGeometryMaskVisualizer()
  : Node("robot_geometry_mask_visualizer"),
    input_topic_(declare_parameter<std::string>("input_topic", "/robot_geometry/mask")),
    output_topic_(declare_parameter<std::string>("output_topic", "/robot_geometry/mask_points")),
    bounds_topic_(declare_parameter<std::string>("bounds_topic", "/robot_geometry/mask_bounds")),
    max_points_(static_cast<std::size_t>(declare_parameter<int64_t>("max_points", 0))),
    max_rate_hz_(declare_parameter<double>("max_rate_hz", 5.0))
  {
    if (max_rate_hz_ <= 0.0 || !std::isfinite(max_rate_hz_)) {
      throw std::invalid_argument("max_rate_hz must be finite and positive");
    }
    const auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();
    publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_topic_, qos);
    const auto marker_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    bounds_publisher_ =
      create_publisher<visualization_msgs::msg::Marker>(bounds_topic_, marker_qos);
    subscription_ = create_subscription<robot_geometry_mask_msgs::msg::DenseRobotMask>(
      input_topic_, qos,
      std::bind(&RobotGeometryMaskVisualizer::on_mask, this, std::placeholders::_1));
    const auto period = std::chrono::duration<double>(1.0 / max_rate_hz_);
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&RobotGeometryMaskVisualizer::publish_latest, this));
  }

private:
  void on_mask(const robot_geometry_mask_msgs::msg::DenseRobotMask::ConstSharedPtr mask)
  {
    if (!bounds_published_ && has_bounds_subscribers()) {
      try {
        bounds_publisher_->publish(mask_to_bounds_marker(*mask));
        bounds_published_ = true;
      } catch (const std::invalid_argument & error) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000, "Rejected robot mask bounds: %s", error.what());
      }
    }
    {
      std::lock_guard<std::mutex> lock(mask_mutex_);
      latest_mask_ = mask;
    }
  }

  void publish_latest()
  {
    if (!has_point_cloud_subscribers()) {
      return;
    }
    robot_geometry_mask_msgs::msg::DenseRobotMask::ConstSharedPtr mask;
    {
      std::lock_guard<std::mutex> lock(mask_mutex_);
      mask = latest_mask_;
    }
    if (!mask) {
      return;
    }
    try {
      publisher_->publish(mask_to_point_cloud(*mask, max_points_));
    } catch (const std::invalid_argument & error) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Rejected robot mask: %s", error.what());
    }
  }

  bool has_point_cloud_subscribers() const
  {
    return publisher_->get_subscription_count() > 0U ||
           publisher_->get_intra_process_subscription_count() > 0U;
  }

  bool has_bounds_subscribers() const
  {
    return bounds_publisher_->get_subscription_count() > 0U ||
           bounds_publisher_->get_intra_process_subscription_count() > 0U;
  }

  std::string input_topic_;
  std::string output_topic_;
  std::string bounds_topic_;
  std::size_t max_points_;
  double max_rate_hz_;
  bool bounds_published_{false};
  std::mutex mask_mutex_;
  robot_geometry_mask_msgs::msg::DenseRobotMask::ConstSharedPtr latest_mask_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr bounds_publisher_;
  rclcpp::Subscription<robot_geometry_mask_msgs::msg::DenseRobotMask>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rpp_robot_geometry_mask

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<rpp_robot_geometry_mask::RobotGeometryMaskVisualizer>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("robot_geometry_mask_visualizer"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}