// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_ROS_MESH_MARKER_HPP
#define TSDF_ESDF_ROS_MESH_MARKER_HPP

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <geometry_msgs/msg/point.hpp>
#include <std_msgs/msg/color_rgba.hpp>
#include <string>
#include <tsdf_esdf_msgs/msg/mesh_product.hpp>
#include <visualization_msgs/msg/marker.hpp>

namespace tsdf_esdf_ros
{

struct MeshMarkerStyle
{
  float r = 0.5f;
  float g = 0.5f;
  float b = 0.5f;
  float a = 1.0f;
  std::string ns = "mesh_surface";
  std::int32_t id = 0;
};

inline bool convertMeshProductToMarker(
  const tsdf_esdf_msgs::msg::MeshProduct & mesh, const MeshMarkerStyle & style,
  visualization_msgs::msg::Marker * marker)
{
  if (
    marker == 0 || mesh.grid.frame_id.empty() || mesh.vertices_xyz.empty() ||
    mesh.vertices_xyz.size() % 9u != 0u) {
    return false;
  }
  for (std::size_t i = 0u; i < mesh.vertices_xyz.size(); ++i) {
    if (!std::isfinite(mesh.vertices_xyz[i])) return false;
  }

  const std::size_t vertex_count = mesh.vertices_xyz.size() / 3u;

  marker->header.frame_id = mesh.grid.frame_id;
  marker->header.stamp = mesh.product_stamp;
  marker->ns = style.ns;
  marker->id = style.id;
  marker->type = visualization_msgs::msg::Marker::TRIANGLE_LIST;
  marker->action = visualization_msgs::msg::Marker::ADD;
  marker->pose.position.x = 0.0;
  marker->pose.position.y = 0.0;
  marker->pose.position.z = 0.0;
  marker->pose.orientation.x = 0.0;
  marker->pose.orientation.y = 0.0;
  marker->pose.orientation.z = 0.0;
  marker->pose.orientation.w = 1.0;
  marker->scale.x = 1.0;
  marker->scale.y = 1.0;
  marker->scale.z = 1.0;
  marker->color.r = style.r;
  marker->color.g = style.g;
  marker->color.b = style.b;
  marker->color.a = style.a;
  marker->points.resize(vertex_count);
  marker->colors.resize(vertex_count);

  for (std::size_t triangle = 0u; triangle < vertex_count / 3u; ++triangle) {
    const std::size_t source_base = triangle * 3u;
    const std::size_t output_base = triangle * 3u;
    for (std::size_t corner = 0u; corner < 3u; ++corner) {
      const std::size_t source_i = source_base + corner;
      const std::size_t forward_i = output_base + corner;
      marker->points[forward_i].x = mesh.vertices_xyz[3u * source_i + 0u];
      marker->points[forward_i].y = mesh.vertices_xyz[3u * source_i + 1u];
      marker->points[forward_i].z = mesh.vertices_xyz[3u * source_i + 2u];
      marker->colors[forward_i].r = style.r;
      marker->colors[forward_i].g = style.g;
      marker->colors[forward_i].b = style.b;
      marker->colors[forward_i].a = style.a;
    }
  }
  return true;
}

}  // namespace tsdf_esdf_ros

#endif
