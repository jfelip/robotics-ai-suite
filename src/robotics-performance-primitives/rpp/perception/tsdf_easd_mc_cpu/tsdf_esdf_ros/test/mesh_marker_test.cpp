// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cmath>
#include <tsdf_esdf_msgs/msg/mesh_product.hpp>
#include <tsdf_esdf_ros/mesh_marker.hpp>

namespace
{

tsdf_esdf_msgs::msg::MeshProduct makeMesh()
{
  tsdf_esdf_msgs::msg::MeshProduct mesh;
  mesh.grid.frame_id = "map";
  mesh.vertices_xyz = {1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f, 7.0f, 8.0f, 9.0f};
  mesh.product_stamp.sec = 12;
  mesh.product_stamp.nanosec = 34u;
  mesh.product_sequence = 1u;
  mesh.field_instance_id = "field-a";
  return mesh;
}

}  // namespace

TEST(MeshMarker, ConvertsTriangleAndMetadata)
{
  const auto mesh = makeMesh();
  tsdf_esdf_ros::MeshMarkerStyle style;
  visualization_msgs::msg::Marker marker;
  ASSERT_TRUE(tsdf_esdf_ros::convertMeshProductToMarker(mesh, style, &marker));
  EXPECT_EQ(marker.type, visualization_msgs::msg::Marker::TRIANGLE_LIST);
  EXPECT_EQ(marker.action, visualization_msgs::msg::Marker::ADD);
  EXPECT_EQ(marker.ns, "mesh_surface");
  EXPECT_EQ(marker.id, 0);
  ASSERT_EQ(marker.points.size(), 3u);
  EXPECT_FLOAT_EQ(marker.points[0].x, 1.0f);
  EXPECT_FLOAT_EQ(marker.points[1].y, 5.0f);
  EXPECT_FLOAT_EQ(marker.points[2].z, 9.0f);
  EXPECT_EQ(marker.header.frame_id, "map");
  EXPECT_EQ(marker.header.stamp.sec, 12);
  EXPECT_EQ(marker.header.stamp.nanosec, 34u);
  EXPECT_FLOAT_EQ(marker.scale.x, 1.0f);
  EXPECT_FLOAT_EQ(marker.pose.orientation.w, 1.0f);
  ASSERT_EQ(marker.colors.size(), 3u);
  EXPECT_FLOAT_EQ(marker.colors[0].r, 0.5f);
  EXPECT_FLOAT_EQ(marker.colors[0].b, 0.5f);
  EXPECT_FLOAT_EQ(marker.colors[0].a, 1.0f);
  EXPECT_FLOAT_EQ(marker.color.r, 0.5f);
  EXPECT_FLOAT_EQ(marker.color.b, 0.5f);
  EXPECT_FLOAT_EQ(marker.color.a, 1.0f);
}

TEST(MeshMarker, UsesUniformColorDespiteMeshColorData)
{
  auto mesh = makeMesh();
  mesh.color_mode = 1u;
  mesh.color_status = 2u;
  mesh.colored_vertex_count = 3u;
  mesh.colors_rgba = {255u, 0u, 128u, 64u, 0u, 255u, 64u, 128u, 10u, 20u, 30u, 40u};
  visualization_msgs::msg::Marker marker;
  ASSERT_TRUE(
    tsdf_esdf_ros::convertMeshProductToMarker(mesh, tsdf_esdf_ros::MeshMarkerStyle(), &marker));
  ASSERT_EQ(marker.colors.size(), 3u);
  EXPECT_FLOAT_EQ(marker.colors[0].r, 0.5f);
  EXPECT_FLOAT_EQ(marker.colors[0].b, 0.5f);
  EXPECT_FLOAT_EQ(marker.colors[0].a, 1.0f);
  EXPECT_FLOAT_EQ(marker.colors[2].r, 0.5f);
  EXPECT_FLOAT_EQ(marker.colors[2].b, 0.5f);
}

TEST(MeshMarker, AcceptsMissingNormalsAndFallsBackForMalformedColors)
{
  auto mesh = makeMesh();
  mesh.colors_rgba = {255u};
  mesh.color_mode = 1u;
  mesh.color_status = 1u;
  visualization_msgs::msg::Marker marker;
  ASSERT_TRUE(
    tsdf_esdf_ros::convertMeshProductToMarker(mesh, tsdf_esdf_ros::MeshMarkerStyle(), &marker));
  EXPECT_EQ(marker.points.size(), 3u);
  ASSERT_EQ(marker.colors.size(), 3u);
  EXPECT_FLOAT_EQ(marker.colors[0].r, 0.5f);
  EXPECT_FLOAT_EQ(marker.colors[0].b, 0.5f);
}

TEST(MeshMarker, RejectsEmptyIncompleteAndNonFiniteGeometry)
{
  auto mesh = makeMesh();
  visualization_msgs::msg::Marker marker;
  mesh.vertices_xyz.clear();
  EXPECT_FALSE(tsdf_esdf_ros::convertMeshProductToMarker(mesh, {}, &marker));
  mesh = makeMesh();
  mesh.vertices_xyz.pop_back();
  EXPECT_FALSE(tsdf_esdf_ros::convertMeshProductToMarker(mesh, {}, &marker));
  mesh = makeMesh();
  mesh.vertices_xyz[0] = std::nanf("");
  EXPECT_FALSE(tsdf_esdf_ros::convertMeshProductToMarker(mesh, {}, &marker));
  EXPECT_FALSE(tsdf_esdf_ros::convertMeshProductToMarker(mesh, {}, nullptr));
}
