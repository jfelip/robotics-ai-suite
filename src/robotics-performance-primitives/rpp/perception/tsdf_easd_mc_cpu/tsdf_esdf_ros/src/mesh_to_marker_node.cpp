// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <tsdf_esdf_msgs/msg/mesh_product.hpp>
#include <tsdf_esdf_ros/mesh_marker.hpp>
#include <visualization_msgs/msg/marker.hpp>

namespace tsdf_esdf_ros
{
namespace
{

struct MeshVertexBounds
{
  float min_x = std::numeric_limits<float>::infinity();
  float min_y = std::numeric_limits<float>::infinity();
  float min_z = std::numeric_limits<float>::infinity();
  float max_x = -std::numeric_limits<float>::infinity();
  float max_y = -std::numeric_limits<float>::infinity();
  float max_z = -std::numeric_limits<float>::infinity();
  std::size_t nonfinite_count = 0u;
};

MeshVertexBounds computeVertexBounds(
  const tsdf_esdf_msgs::msg::MeshProduct::_vertices_xyz_type & vertices_xyz)
{
  MeshVertexBounds bounds;
  for (std::size_t i = 0u; i + 2u < vertices_xyz.size(); i += 3u) {
    const float x = vertices_xyz[i + 0u];
    const float y = vertices_xyz[i + 1u];
    const float z = vertices_xyz[i + 2u];
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
      ++bounds.nonfinite_count;
      continue;
    }
    bounds.min_x = std::min(bounds.min_x, x);
    bounds.min_y = std::min(bounds.min_y, y);
    bounds.min_z = std::min(bounds.min_z, z);
    bounds.max_x = std::max(bounds.max_x, x);
    bounds.max_y = std::max(bounds.max_y, y);
    bounds.max_z = std::max(bounds.max_z, z);
  }
  return bounds;
}

}  // namespace

class MeshToMarkerNode final : public rclcpp::Node
{
public:
  MeshToMarkerNode() : Node("tsdf_esdf_mesh_visualizer"), last_sequence_(0u)
  {
    const std::string mesh_topic = declare_parameter("mesh_topic", "field/mesh");
    const std::string marker_topic =
      declare_parameter("marker_topic", "field/markers/mesh_surface");
    style_.ns = declare_parameter("marker_namespace", "mesh_surface");
    style_.id = declare_parameter("marker_id", 0);
    style_.r = 0.5f;
    style_.g = 0.5f;
    style_.b = 0.5f;
    style_.a = 1.0f;

    const auto qos = rclcpp::QoS(1).reliable().durability_volatile();
    marker_publisher_ = create_publisher<visualization_msgs::msg::Marker>(marker_topic, qos);
    mesh_subscription_ = create_subscription<tsdf_esdf_msgs::msg::MeshProduct>(
      mesh_topic, qos,
      [this](const tsdf_esdf_msgs::msg::MeshProduct::ConstSharedPtr mesh) { handleMesh(*mesh); });
  }

private:
  void handleMesh(const tsdf_esdf_msgs::msg::MeshProduct & mesh)
  {
    if (marker_publisher_->get_subscription_count() == 0u) {
      return;
    }
    if (mesh.product_sequence != 0u && mesh.product_sequence <= last_sequence_) {
      return;
    }
    if (!field_instance_id_.empty() && field_instance_id_ != mesh.field_instance_id) {
      RCLCPP_WARN(
        get_logger(), "Mesh field_instance_id changed from '%s' to '%s'",
        field_instance_id_.c_str(), mesh.field_instance_id.c_str());
    }
    if (mesh.vertices_xyz.empty()) {
      RCLCPP_WARN(get_logger(), "Received empty mesh geometry; retaining last marker");
      return;
    }

    const MeshVertexBounds bounds = computeVertexBounds(mesh.vertices_xyz);
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "mesh diagnostic seq=%lu grid=%ux%ux%u voxel=%.6f "
      "origin=(%.3f,%.3f,%.3f) frame=%s vertices=%lu triangles=%lu "
      "bounds=[(%.3f,%.3f,%.3f)->(%.3f,%.3f,%.3f)] nonfinite_vertices=%lu",
      static_cast<unsigned long>(mesh.product_sequence), mesh.grid.nx, mesh.grid.ny, mesh.grid.nz,
      mesh.grid.voxel_size_m, mesh.grid.origin_m.x, mesh.grid.origin_m.y, mesh.grid.origin_m.z,
      mesh.grid.frame_id.c_str(), static_cast<unsigned long>(mesh.vertices_xyz.size() / 3u),
      static_cast<unsigned long>(mesh.vertices_xyz.size() / 9u), bounds.min_x, bounds.min_y,
      bounds.min_z, bounds.max_x, bounds.max_y, bounds.max_z,
      static_cast<unsigned long>(bounds.nonfinite_count));

    if (!validateMeshForMarker(mesh, bounds)) {
      return;
    }

    visualization_msgs::msg::Marker marker;
    if (!convertMeshProductToMarker(mesh, style_, &marker)) {
      RCLCPP_WARN(
        get_logger(), "Rejected mesh seq=%lu after diagnostics: unsafe geometry",
        static_cast<unsigned long>(mesh.product_sequence));
      return;
    }
    marker_publisher_->publish(marker);
    last_sequence_ = mesh.product_sequence;
    field_instance_id_ = mesh.field_instance_id;
  }

  bool validateMeshForMarker(
    const tsdf_esdf_msgs::msg::MeshProduct & mesh, const MeshVertexBounds & bounds)
  {
    if (mesh.vertices_xyz.size() % 9u != 0u) {
      RCLCPP_WARN(
        get_logger(),
        "Rejected mesh seq=%lu: vertex scalar count=%lu is not a "
        "multiple of 9 (complete triangle soup required)",
        static_cast<unsigned long>(mesh.product_sequence),
        static_cast<unsigned long>(mesh.vertices_xyz.size()));
      return false;
    }
    if (mesh.grid.frame_id.empty()) {
      RCLCPP_WARN(
        get_logger(), "Rejected mesh seq=%lu: empty grid frame_id",
        static_cast<unsigned long>(mesh.product_sequence));
      return false;
    }
    if (bounds.nonfinite_count != 0u) {
      RCLCPP_WARN(
        get_logger(), "Rejected mesh seq=%lu: %lu nonfinite vertices",
        static_cast<unsigned long>(mesh.product_sequence),
        static_cast<unsigned long>(bounds.nonfinite_count));
      return false;
    }
    return true;
  }

  MeshMarkerStyle style_;
  std::uint64_t last_sequence_;
  std::string field_instance_id_;
  rclcpp::Subscription<tsdf_esdf_msgs::msg::MeshProduct>::SharedPtr mesh_subscription_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_publisher_;
};

}  // namespace tsdf_esdf_ros

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<tsdf_esdf_ros::MeshToMarkerNode>());
  rclcpp::shutdown();
  return 0;
}
