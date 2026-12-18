// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <stdexcept>
#include <string>
#include <tsdf_esdf/field/voxel_flags.hpp>
#include <tsdf_esdf_msgs/msg/esdf_product.hpp>
#include <tsdf_esdf_ros/product_validation.hpp>

namespace
{

class EsdfPointCloudNode final : public rclcpp::Node
{
public:
  EsdfPointCloudNode() : Node("tsdf_esdf_point_cloud")
  {
    const std::string input_topic = declare_parameter<std::string>("esdf_topic", "field/esdf");
    const std::string output_topic =
      declare_parameter<std::string>("point_cloud_topic", "field/esdf_points");
    const std::string negative_topic =
      declare_parameter<std::string>("negative_point_cloud_topic", "field/esdf_points/negative");
    const std::string zero_topic =
      declare_parameter<std::string>("zero_point_cloud_topic", "field/esdf_points/zero");
    max_distance_m_ = declare_parameter<double>("max_distance_m", 0.15);
    max_points_ = static_cast<std::size_t>(declare_parameter<int64_t>("max_points", 0));
    decimation_ = static_cast<std::uint32_t>(declare_parameter<int64_t>("decimation", 1));
    require_mask_applied_ = declare_parameter<bool>("require_mask_applied", true);
    const double max_publish_rate_hz = declare_parameter<double>("max_publish_rate_hz", 15.0);
    if (
      !std::isfinite(max_distance_m_) || max_distance_m_ < 0.0 || decimation_ == 0u ||
      !std::isfinite(max_publish_rate_hz) || max_publish_rate_hz <= 0.0) {
      throw std::invalid_argument("ESDF point cloud configuration is invalid");
    }

    publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      output_topic, rclcpp::QoS(1).best_effort().durability_volatile());
    negative_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      negative_topic, rclcpp::QoS(1).best_effort().durability_volatile());
    zero_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      zero_topic, rclcpp::QoS(1).best_effort().durability_volatile());
    subscription_ = create_subscription<tsdf_esdf_msgs::msg::EsdfProduct>(
      input_topic, rclcpp::QoS(1).reliable().durability_volatile(),
      [this](tsdf_esdf_msgs::msg::EsdfProduct::ConstSharedPtr message) {
        latest_ = std::move(message);
      });
    const auto period = std::chrono::duration<double>(1.0 / max_publish_rate_hz);
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period), [this]() { publishLatest(); });
  }

private:
  bool visible(
    const tsdf_esdf_msgs::msg::EsdfProduct & product, std::size_t index, int category = 0) const
  {
    const std::uint8_t rejected = static_cast<std::uint8_t>(tsdf_esdf::VoxelFlags::Invalid) |
                                  static_cast<std::uint8_t>(tsdf_esdf::VoxelFlags::Unseen) |
                                  static_cast<std::uint8_t>(tsdf_esdf::VoxelFlags::RobotMask);
    const float distance = product.distances_m[index];
    const bool category_match = category == 0  ? distance <= 0.0f
                                : category < 0 ? distance < 0.0f
                                               : distance == 0.0f;
    return index % decimation_ == 0u && category_match && (product.flags[index] & rejected) == 0u &&
           std::isfinite(distance) &&
           (max_distance_m_ == 0.0 || std::abs(distance) <= max_distance_m_);
  }

  sensor_msgs::msg::PointCloud2 makeCloud(
    const tsdf_esdf_msgs::msg::EsdfProduct & product, std::size_t voxel_count, int category) const
  {
    std::size_t point_count = 0u;
    for (std::size_t index = 0u; index < voxel_count; ++index) {
      if (visible(product, index, category) && (max_points_ == 0u || point_count < max_points_)) {
        ++point_count;
      }
    }
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.frame_id = product.grid.frame_id;
    cloud.header.stamp = product.product_stamp;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2Fields(
      4, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1,
      sensor_msgs::msg::PointField::FLOAT32, "z", 1, sensor_msgs::msg::PointField::FLOAT32,
      "intensity", 1, sensor_msgs::msg::PointField::FLOAT32);
    modifier.resize(point_count);
    sensor_msgs::PointCloud2Iterator<float> x(cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> y(cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> z(cloud, "z");
    sensor_msgs::PointCloud2Iterator<float> intensity(cloud, "intensity");
    std::size_t emitted = 0u;
    const std::size_t xy =
      static_cast<std::size_t>(product.grid.nx) * static_cast<std::size_t>(product.grid.ny);
    for (std::size_t index = 0u; index < voxel_count && emitted < point_count; ++index) {
      if (!visible(product, index, category)) {
        continue;
      }
      const std::size_t voxel_z = index / xy;
      const std::size_t remainder = index % xy;
      const std::size_t voxel_y = remainder / product.grid.nx;
      const std::size_t voxel_x = remainder % product.grid.nx;
      *x = static_cast<float>(product.grid.origin_m.x) +
           (static_cast<float>(voxel_x) + 0.5f) * product.grid.voxel_size_m;
      *y = static_cast<float>(product.grid.origin_m.y) +
           (static_cast<float>(voxel_y) + 0.5f) * product.grid.voxel_size_m;
      *z = static_cast<float>(product.grid.origin_m.z) +
           (static_cast<float>(voxel_z) + 0.5f) * product.grid.voxel_size_m;
      *intensity = product.distances_m[index];
      ++x;
      ++y;
      ++z;
      ++intensity;
      ++emitted;
    }
    return cloud;
  }

  void publishLatest()
  {
    if (
      !latest_ || latest_->product_sequence == last_sequence_ ||
      (publisher_->get_subscription_count() == 0u &&
       negative_publisher_->get_subscription_count() == 0u &&
       zero_publisher_->get_subscription_count() == 0u)) {
      return;
    }
    const auto & product = *latest_;
    std::size_t voxel_count = 0u;
    if (
      !tsdf_esdf_ros::validGrid(product.grid) ||
      !tsdf_esdf_ros::checkedVoxelCount(product.grid, &voxel_count) ||
      !tsdf_esdf_ros::validEsdfArrays(product, voxel_count) ||
      (require_mask_applied_ && !product.mask_applied)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Rejected invalid or unmasked ESDF product");
      return;
    }

    if (publisher_->get_subscription_count() != 0u) {
      publisher_->publish(makeCloud(product, voxel_count, 0));
    }
    if (negative_publisher_->get_subscription_count() != 0u) {
      negative_publisher_->publish(makeCloud(product, voxel_count, -1));
    }
    if (zero_publisher_->get_subscription_count() != 0u) {
      zero_publisher_->publish(makeCloud(product, voxel_count, 1));
    }
    last_sequence_ = product.product_sequence;
  }

  double max_distance_m_{0.0};
  std::size_t max_points_{0u};
  std::uint32_t decimation_{1u};
  bool require_mask_applied_{true};
  std::uint64_t last_sequence_{0u};
  tsdf_esdf_msgs::msg::EsdfProduct::ConstSharedPtr latest_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr negative_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr zero_publisher_;
  rclcpp::Subscription<tsdf_esdf_msgs::msg::EsdfProduct>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<EsdfPointCloudNode>());
  rclcpp::shutdown();
  return 0;
}