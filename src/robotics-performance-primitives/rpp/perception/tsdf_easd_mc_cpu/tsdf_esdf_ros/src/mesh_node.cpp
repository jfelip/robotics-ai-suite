// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <Eigen/Core>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <stdexcept>
#include <string>
#include <tsdf_esdf/field/tsdf_volume.hpp>
#include <tsdf_esdf/geometry/grid.hpp>
#include <tsdf_esdf/surface/marching_cubes_reference.hpp>
#include <tsdf_esdf_msgs/msg/esdf_product.hpp>
#include <tsdf_esdf_msgs/msg/mesh_product.hpp>
#include <tsdf_esdf_msgs/msg/tsdf_product.hpp>
#include <tsdf_esdf_ros/mesh_consumer.hpp>
#include <tsdf_esdf_ros/product_validation.hpp>
#include <vector>

namespace
{

constexpr std::uint32_t kMaxMeshGridDimension = 512u;

class MeshNode final : public rclcpp::Node
{
public:
  MeshNode()
  : Node("tsdf_esdf_mesh"),
    mesh_publisher_(create_publisher<tsdf_esdf_msgs::msg::MeshProduct>(
      declare_parameter<std::string>("mesh_topic", "field/mesh"),
      rclcpp::QoS(1).reliable().durability_volatile()))
  {
    const auto tsdf_topic = declare_parameter<std::string>("tsdf_topic", "field/tsdf");
    const auto esdf_topic = declare_parameter<std::string>("esdf_topic", "field/esdf");
    tsdf_subscription_ = create_subscription<tsdf_esdf_msgs::msg::TsdfProduct>(
      tsdf_topic, rclcpp::QoS(1).reliable().durability_volatile(),
      [this](tsdf_esdf_msgs::msg::TsdfProduct::ConstSharedPtr message) {
        latest_tsdf_ = message;
        tryPublish();
      });
    esdf_subscription_ = create_subscription<tsdf_esdf_msgs::msg::EsdfProduct>(
      esdf_topic, rclcpp::QoS(1).reliable().durability_volatile(),
      [this](tsdf_esdf_msgs::msg::EsdfProduct::ConstSharedPtr message) {
        latest_esdf_ = message;
        tryPublish();
      });
    RCLCPP_INFO(get_logger(), "mesh consumer active");
  }

private:
  void tryPublish()
  {
    if (mesh_publisher_->get_subscription_count() == 0u) {
      return;
    }
    if (
      !latest_tsdf_ || !latest_esdf_ ||
      latest_tsdf_->product_sequence != latest_esdf_->source_tsdf_sequence ||
      latest_tsdf_->product_sequence == last_published_sequence_) {
      return;
    }
    try {
      const std::size_t count = static_cast<std::size_t>(latest_tsdf_->grid.nx) *
                                latest_tsdf_->grid.ny * latest_tsdf_->grid.nz;
      if (!tsdf_esdf_ros::validProductPair(*latest_tsdf_, *latest_esdf_, count)) {
        throw std::invalid_argument("TSDF/ESDF pair is invalid");
      }
      if (
        latest_tsdf_->grid.nx > kMaxMeshGridDimension ||
        latest_tsdf_->grid.ny > kMaxMeshGridDimension ||
        latest_tsdf_->grid.nz > kMaxMeshGridDimension) {
        throw std::invalid_argument("mesh grid dimension is unsupported");
      }
      const tsdf_esdf::Grid grid(
        static_cast<int>(latest_tsdf_->grid.nx), static_cast<int>(latest_tsdf_->grid.ny),
        static_cast<int>(latest_tsdf_->grid.nz), latest_tsdf_->grid.voxel_size_m,
        Eigen::Vector3f(
          static_cast<float>(latest_tsdf_->grid.origin_m.x),
          static_cast<float>(latest_tsdf_->grid.origin_m.y),
          static_cast<float>(latest_tsdf_->grid.origin_m.z)),
        latest_tsdf_->grid.frame_id);
      std::vector<float> tsdf_values(
        latest_tsdf_->tsdf_values.begin(), latest_tsdf_->tsdf_values.end());
      std::vector<std::uint16_t> weights(
        latest_tsdf_->weights.begin(), latest_tsdf_->weights.end());
      std::vector<std::uint8_t> flags(latest_tsdf_->flags.begin(), latest_tsdf_->flags.end());
      tsdf_esdf::TsdfVolume volume(grid, tsdf_values.data(), weights.data(), flags.data(), count);
      tsdf_esdf::Surface surface;
      tsdf_esdf::MarchingCubesReference marching_cubes;
      tsdf_esdf::MarchingCubesStats extraction_stats;
      marching_cubes.extractInto(volume, &surface, &extraction_stats);
      RCLCPP_INFO(
        get_logger(),
        "mesh extraction sequence=%lu cells=%lu incomplete=%lu complete=%lu "
        "surface_cells=%lu triangles=%lu",
        static_cast<unsigned long>(latest_tsdf_->product_sequence),
        static_cast<unsigned long>(extraction_stats.cells_visited),
        static_cast<unsigned long>(extraction_stats.cells_incomplete),
        static_cast<unsigned long>(extraction_stats.cells_complete),
        static_cast<unsigned long>(extraction_stats.cells_with_surface),
        static_cast<unsigned long>(extraction_stats.triangles_emitted));
      if (surface.vertexCount() == 0u) {
        RCLCPP_DEBUG(
          get_logger(), "no surface for TSDF sequence=%lu",
          static_cast<unsigned long>(latest_tsdf_->product_sequence));
        return;
      }
      tsdf_esdf_msgs::msg::MeshProduct mesh;
      tsdf_esdf_ros::populateMeshFromSurface(surface, *latest_tsdf_, &mesh);
      mesh.source_esdf_sequence = latest_esdf_->product_sequence;
      mesh_publisher_->publish(std::move(mesh));
      last_published_sequence_ = latest_tsdf_->product_sequence;
    } catch (const std::exception & error) {
      RCLCPP_WARN(get_logger(), "mesh pair rejected: %s", error.what());
    }
  }

  rclcpp::Subscription<tsdf_esdf_msgs::msg::TsdfProduct>::SharedPtr tsdf_subscription_;
  rclcpp::Subscription<tsdf_esdf_msgs::msg::EsdfProduct>::SharedPtr esdf_subscription_;
  rclcpp::Publisher<tsdf_esdf_msgs::msg::MeshProduct>::SharedPtr mesh_publisher_;
  tsdf_esdf_msgs::msg::TsdfProduct::ConstSharedPtr latest_tsdf_;
  tsdf_esdf_msgs::msg::EsdfProduct::ConstSharedPtr latest_esdf_;
  std::uint64_t last_published_sequence_{0u};
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MeshNode>());
  rclcpp::shutdown();
  return 0;
}
