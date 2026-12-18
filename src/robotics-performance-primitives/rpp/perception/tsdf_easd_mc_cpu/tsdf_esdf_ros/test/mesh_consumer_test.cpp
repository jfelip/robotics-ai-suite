// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <Eigen/Core>
#include <cstdint>
#include <tsdf_esdf/surface/surface.hpp>
#include <tsdf_esdf_msgs/msg/mesh_product.hpp>
#include <tsdf_esdf_msgs/msg/tsdf_product.hpp>
#include <tsdf_esdf_ros/mesh_consumer.hpp>

namespace
{

tsdf_esdf_msgs::msg::TsdfProduct sourceProduct()
{
  tsdf_esdf_msgs::msg::TsdfProduct source;
  source.schema_version = 1u;
  source.field_instance_id = "mesh-field";
  source.grid.schema_version = 1u;
  source.grid.nx = 2u;
  source.grid.ny = 2u;
  source.grid.nz = 2u;
  source.grid.voxel_size_m = 0.1f;
  source.grid.frame_id = "map";
  source.grid.configuration_id = 4u;
  source.grid.cache_generation = 5u;
  source.grid.configuration_commit_sequence = 6u;
  source.grid.flag_layout_version = 1u;
  source.product_sequence = 7u;
  return source;
}

}  // namespace

TEST(MeshConsumer, ConvertsTriangleSoupAndPreservesCaptureIdentity)
{
  tsdf_esdf::Surface surface;
  surface.addTriangle(
    Eigen::Vector3f(0.0f, 0.0f, 0.0f), Eigen::Vector3f(1.0f, 0.0f, 0.0f),
    Eigen::Vector3f(0.0f, 1.0f, 0.0f));
  tsdf_esdf_msgs::msg::MeshProduct mesh;
  const tsdf_esdf_msgs::msg::TsdfProduct source = sourceProduct();
  tsdf_esdf_ros::populateMeshFromSurface(surface, source, &mesh);
  ASSERT_TRUE(tsdf_esdf_ros::validMeshProduct(mesh));
  EXPECT_EQ(mesh.vertices_xyz.size(), 9u);
  EXPECT_EQ(mesh.normals_xyz.size(), 9u);
  EXPECT_EQ(mesh.scalar_values.size(), 3u);
  EXPECT_EQ(mesh.source_tsdf_sequence, 7u);
  EXPECT_EQ(mesh.grid.frame_id, "map");
  EXPECT_EQ(mesh.payload_bytes, tsdf_esdf_ros::meshPayloadBytes(mesh));
}

TEST(MeshConsumer, RejectsMalformedColorAndRetainsLatestOnlyProduct)
{
  tsdf_esdf_msgs::msg::MeshProduct mesh;
  const tsdf_esdf_msgs::msg::TsdfProduct source = sourceProduct();
  tsdf_esdf::Surface surface;
  surface.addTriangle(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitX(), Eigen::Vector3f::UnitY());
  tsdf_esdf_ros::populateMeshFromSurface(surface, source, &mesh);
  tsdf_esdf_ros::MeshConsumerStore store;
  ASSERT_TRUE(store.replace(mesh));
  EXPECT_FALSE(store.replace(mesh));
  tsdf_esdf_msgs::msg::MeshProduct malformed = mesh;
  malformed.color_mode = tsdf_esdf_ros::mesh_limits::kColorModeRgba;
  malformed.color_status = tsdf_esdf_ros::mesh_limits::kColorStatusComplete;
  malformed.payload_bytes = tsdf_esdf_ros::meshPayloadBytes(malformed);
  EXPECT_FALSE(store.replace(malformed));
  EXPECT_EQ(store.acquire()->product_sequence, 7u);
}
