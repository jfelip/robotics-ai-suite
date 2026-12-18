// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <tsdf_esdf_msgs/msg/esdf_product.hpp>

TEST(ProductSerialization, EsdfRoundTripPreservesOwnedPayload)
{
  tsdf_esdf_msgs::msg::EsdfProduct source;
  source.schema_version = 1u;
  source.field_instance_id = "serialization-test";
  source.product_sequence = 7u;
  source.source_tsdf_sequence = 7u;
  source.cache_generation = 3u;
  source.esdf_in_meters = true;
  source.grid.schema_version = 1u;
  source.grid.nx = 2u;
  source.grid.ny = 1u;
  source.grid.nz = 1u;
  source.grid.voxel_size_m = 0.1f;
  source.grid.frame_id = "map";
  source.grid.configuration_id = 4u;
  source.grid.cache_generation = 3u;
  source.grid.configuration_commit_sequence = 5u;
  source.grid.flag_layout_version = 1u;
  source.distances_m = {0.25f, 0.5f};
  source.flags = {1u, 2u};

  rclcpp::Serialization<tsdf_esdf_msgs::msg::EsdfProduct> serialization;
  rclcpp::SerializedMessage wire;
  serialization.serialize_message(&source, &wire);

  tsdf_esdf_msgs::msg::EsdfProduct restored;
  serialization.deserialize_message(&wire, &restored);
  EXPECT_EQ(restored.schema_version, source.schema_version);
  EXPECT_EQ(restored.field_instance_id, source.field_instance_id);
  EXPECT_EQ(restored.product_sequence, source.product_sequence);
  EXPECT_EQ(restored.source_tsdf_sequence, source.source_tsdf_sequence);
  EXPECT_EQ(restored.distances_m, source.distances_m);
  EXPECT_EQ(restored.flags, source.flags);
  EXPECT_EQ(restored.grid.frame_id, source.grid.frame_id);
  EXPECT_EQ(restored.grid.cache_generation, source.grid.cache_generation);
}
