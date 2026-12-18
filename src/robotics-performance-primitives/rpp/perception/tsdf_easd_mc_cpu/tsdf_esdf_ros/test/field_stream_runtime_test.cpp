// SPDX-FileCopyrightText: 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <Eigen/Core>
#include <cstdint>
#include <string>
#include <tsdf_esdf/field/configuration_fingerprint.hpp>
#include <tsdf_esdf/snapshot/field_snapshot.hpp>
#include <tsdf_esdf_ros/field_instance_id.hpp>
#include <tsdf_esdf_ros/field_stream_runtime.hpp>
#include <vector>

namespace
{

tsdf_esdf::FieldSnapshot makeSnapshot(std::uint64_t sequence)
{
  const tsdf_esdf::Grid grid(1, 1, 1, 0.1f, Eigen::Vector3f::Zero(), "map");
  tsdf_esdf::TsdfVolume tsdf(grid);
  tsdf_esdf::EsdfVolume esdf(grid);
  tsdf.tsdfData()[0] = -0.25f;
  tsdf.weightData()[0] = 3u;
  tsdf.flagsData()[0] = 1u;
  esdf.esdfData()[0] = 0.2f;
  esdf.flagsData()[0] = 1u;
  tsdf_esdf::Surface surface;
  tsdf_esdf::FieldProductMetadata metadata;
  metadata.sequence = sequence;
  metadata.source_frame_id = "rig";
  metadata.grid_frame_id = "map";
  metadata.configuration_version = tsdf_esdf::gridConfigurationFingerprint(grid);
  metadata.nx = 1;
  metadata.ny = 1;
  metadata.nz = 1;
  metadata.voxel_size_m = 0.1f;
  metadata.origin_m = {{0.0f, 0.0f, 0.0f}};
  metadata.tsdf_count = 1u;
  metadata.weight_count = 1u;
  metadata.tsdf_flags_count = 1u;
  metadata.esdf_count = 1u;
  metadata.esdf_flags_count = 1u;
  return tsdf_esdf::FieldSnapshot(tsdf, esdf, surface, metadata);
}

}  // namespace

TEST(FieldStreamRuntime, PublishesOnlyCommittedMonotonicProducts)
{
  tsdf_esdf_ros::OwnedFieldStreamRuntime runtime;
  const auto field_instance_id = tsdf_esdf_ros::make_field_instance_id("field");
  std::vector<std::uint64_t> sequences;
  runtime.configure(
    tsdf_esdf::Grid(1, 1, 1, 0.1f, Eigen::Vector3f::Zero(), "map"), 9u, 0.2f,
    [&sequences, &field_instance_id](
      const tsdf_esdf_msgs::msg::TsdfProduct & tsdf,
      const tsdf_esdf_msgs::msg::EsdfProduct & esdf) {
      EXPECT_EQ(tsdf.field_instance_id, field_instance_id);
      EXPECT_EQ(esdf.field_instance_id, field_instance_id);
      EXPECT_EQ(tsdf.product_sequence, esdf.product_sequence);
      EXPECT_EQ(tsdf.product_sequence, esdf.source_tsdf_sequence);
      EXPECT_TRUE(tsdf.tsdf_normalized);
      EXPECT_TRUE(esdf.esdf_in_meters);
      sequences.push_back(tsdf.product_sequence);
    });
  EXPECT_EQ(runtime.state(), tsdf_esdf_ros::OwnedFieldStreamRuntime::State::kConfigured);
  runtime.activate();
  builtin_interfaces::msg::Time stamp;
  stamp.sec = 1;
  EXPECT_TRUE(runtime.process(makeSnapshot(1u), field_instance_id, stamp));
  EXPECT_FALSE(runtime.process(makeSnapshot(1u), field_instance_id, stamp));
  EXPECT_TRUE(runtime.process(makeSnapshot(2u), field_instance_id, stamp)) << runtime.lastError();
  EXPECT_EQ(sequences.size(), 2u);
  EXPECT_EQ(sequences[0], 1u);
  EXPECT_EQ(sequences[1], 2u);
  EXPECT_EQ(runtime.publishedCount(), 2u);
  EXPECT_EQ(runtime.droppedCount(), 1u);
}

TEST(FieldStreamRuntime, ProducerRestartChangesIdentityBeforeSequenceCatchup)
{
  const std::string label = "filtered_camera_field";
  const auto original_id = tsdf_esdf_ros::make_field_instance_id(label);
  const auto restarted_id = tsdf_esdf_ros::make_field_instance_id(label);
  ASSERT_NE(original_id, restarted_id);
  const tsdf_esdf::Grid grid(1, 1, 1, 0.1f, Eigen::Vector3f::Zero(), "map");
  std::vector<tsdf_esdf_msgs::msg::EsdfProduct> products;
  const auto publish = [&products](
                         const tsdf_esdf_msgs::msg::TsdfProduct & tsdf,
                         const tsdf_esdf_msgs::msg::EsdfProduct & esdf) {
    EXPECT_EQ(tsdf.field_instance_id, esdf.field_instance_id);
    EXPECT_EQ(tsdf.product_sequence, esdf.product_sequence);
    EXPECT_EQ(tsdf.product_sequence, esdf.source_tsdf_sequence);
    products.push_back(esdf);
  };
  builtin_interfaces::msg::Time stamp;
  stamp.sec = 1;
  {
    tsdf_esdf_ros::OwnedFieldStreamRuntime original;
    original.configure(grid, 9u, 0.2f, publish);
    original.activate();
    ASSERT_TRUE(original.process(makeSnapshot(5000u), original_id, stamp));
  }
  tsdf_esdf_ros::OwnedFieldStreamRuntime restarted;
  restarted.configure(grid, 9u, 0.2f, publish);
  restarted.activate();
  ASSERT_TRUE(restarted.process(makeSnapshot(125u), restarted_id, stamp));
  EXPECT_FALSE(restarted.process(makeSnapshot(125u), restarted_id, stamp));
  EXPECT_FALSE(restarted.process(makeSnapshot(124u), restarted_id, stamp));
  ASSERT_TRUE(restarted.process(makeSnapshot(126u), restarted_id, stamp));

  ASSERT_EQ(products.size(), 3u);
  EXPECT_EQ(products[0].field_instance_id, original_id);
  EXPECT_EQ(products[0].product_sequence, 5000u);
  EXPECT_EQ(products[1].field_instance_id, restarted_id);
  EXPECT_EQ(products[1].product_sequence, 125u);
  EXPECT_EQ(products[2].field_instance_id, restarted_id);
  EXPECT_EQ(products[2].product_sequence, 126u);
  EXPECT_EQ(products[0].grid.configuration_id, products[1].grid.configuration_id);
  EXPECT_EQ(products[0].cache_generation, products[1].cache_generation);
  EXPECT_EQ(restarted.droppedCount(), 2u);
}

TEST(FieldStreamRuntime, RejectsProcessingBeforeActivationAndBadConfiguration)
{
  tsdf_esdf_ros::OwnedFieldStreamRuntime runtime;
  builtin_interfaces::msg::Time stamp;
  EXPECT_FALSE(runtime.process(makeSnapshot(1u), "field", stamp));
  EXPECT_EQ(runtime.droppedCount(), 1u);
  EXPECT_THROW(
    runtime.configure(
      tsdf_esdf::Grid(1, 1, 1, 0.1f, Eigen::Vector3f::Zero(), "map"), 0u, 0.2f,
      tsdf_esdf_ros::OwnedFieldStreamRuntime::PublishCallback()),
    std::invalid_argument);
}

TEST(FieldStreamRuntime, AllowsSequenceRestartAfterReconnectReset)
{
  tsdf_esdf_ros::OwnedFieldStreamRuntime runtime;
  std::vector<std::uint64_t> sequences;
  const tsdf_esdf::Grid grid(1, 1, 1, 0.1f, Eigen::Vector3f::Zero(), "map");
  runtime.configure(
    grid, 9u, 0.2f,
    [&sequences](
      const tsdf_esdf_msgs::msg::TsdfProduct &, const tsdf_esdf_msgs::msg::EsdfProduct &) {
      sequences.push_back(1u);
    });
  runtime.activate();
  builtin_interfaces::msg::Time stamp;
  stamp.sec = 1;
  ASSERT_TRUE(runtime.process(makeSnapshot(2u), "field_epoch_1", stamp));

  runtime.resetForReconnect();
  EXPECT_EQ(runtime.state(), tsdf_esdf_ros::OwnedFieldStreamRuntime::State::kUnconfigured);
  runtime.configure(
    grid, 9u, 0.2f,
    [&sequences](
      const tsdf_esdf_msgs::msg::TsdfProduct &, const tsdf_esdf_msgs::msg::EsdfProduct &) {
      sequences.push_back(2u);
    });
  runtime.activate();
  EXPECT_TRUE(runtime.process(makeSnapshot(1u), "field_epoch_2", stamp));
  EXPECT_EQ(sequences.size(), 2u);
}
