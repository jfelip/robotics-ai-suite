// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_ROS_DOUBLE_BUFFERED_ESDF_HPP
#define TSDF_ESDF_ROS_DOUBLE_BUFFERED_ESDF_HPP

#include <cstdint>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <stdexcept>
#include <string>
#include <tsdf_esdf_msgs/msg/esdf_product.hpp>
#include <tsdf_esdf_ros/esdf_consumer.hpp>

namespace tsdf_esdf_ros
{

// Owns the latest complete ESDF generation. Queries pin one generation so a
// solver cycle cannot observe a mixture of two products.
class DoubleBufferedEsdf final
{
public:
  DoubleBufferedEsdf() = default;

  void setExpectedConfiguration(std::uint64_t configuration_id)
  {
    store_.setExpectedConfiguration(configuration_id);
  }

  bool replace(const tsdf_esdf_msgs::msg::EsdfProduct & product) { return store_.replace(product); }

  std::shared_ptr<const tsdf_esdf::EsdfFieldQuery> acquireQuery() const
  {
    const std::shared_ptr<const ActiveEsdfProduct> active = store_.acquire();
    if (!active) {
      return std::shared_ptr<const tsdf_esdf::EsdfFieldQuery>();
    }
    return std::shared_ptr<const tsdf_esdf::EsdfFieldQuery>(
      new tsdf_esdf::EsdfFieldQuery(active->generation));
  }

  std::uint64_t acceptedCount() const { return store_.acceptedCount(); }
  std::uint64_t rejectedCount() const { return store_.rejectedCount(); }
  std::string lastRejection() const { return store_.lastRejection(); }

private:
  EsdfGenerationStore store_;
};

// Minimal ROS adapter for direct EsdfProduct ingestion. The callback validates
// and swaps only complete immutable generations into the buffer.
class EsdfProductSubscriber final
{
public:
  EsdfProductSubscriber(
    rclcpp::Node & node, const std::string & topic,
    const std::shared_ptr<DoubleBufferedEsdf> & buffer,
    std::uint64_t expected_configuration_id = 0u)
  : buffer_(buffer)
  {
    if (!buffer_) {
      throw std::invalid_argument("ESDF subscriber requires a buffer");
    }
    buffer_->setExpectedConfiguration(expected_configuration_id);
    subscription_ = node.create_subscription<tsdf_esdf_msgs::msg::EsdfProduct>(
      topic, rclcpp::QoS(1).reliable(),
      [buffer](tsdf_esdf_msgs::msg::EsdfProduct::ConstSharedPtr product) {
        buffer->replace(*product);
      });
  }

private:
  std::shared_ptr<DoubleBufferedEsdf> buffer_;
  rclcpp::Subscription<tsdf_esdf_msgs::msg::EsdfProduct>::SharedPtr subscription_;
};

}  // namespace tsdf_esdf_ros

#endif