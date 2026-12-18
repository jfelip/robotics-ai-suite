// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cstdint>
#include <tsdf_esdf_msgs/msg/esdf_product.hpp>
#include <tsdf_esdf_msgs/msg/tsdf_product.hpp>
#include <tsdf_esdf_ros/field_visualizer.hpp>

namespace
{

void fillProducts(
  tsdf_esdf_msgs::msg::TsdfProduct * tsdf, tsdf_esdf_msgs::msg::EsdfProduct * esdf,
  std::uint64_t sequence, bool masked)
{
  tsdf->schema_version = 1u;
  tsdf->field_instance_id = "visualizer";
  tsdf->grid.schema_version = 1u;
  tsdf->grid.nx = 4u;
  tsdf->grid.ny = 3u;
  tsdf->grid.nz = 2u;
  tsdf->grid.voxel_size_m = 0.5f;
  tsdf->grid.origin_m.x = -1.0;
  tsdf->grid.origin_m.y = 2.0;
  tsdf->grid.origin_m.z = 3.0;
  tsdf->grid.frame_id = "map";
  tsdf->grid.configuration_id = 8u;
  tsdf->grid.cache_generation = 4u;
  tsdf->grid.configuration_commit_sequence = 2u;
  tsdf->grid.flag_layout_version = 1u;
  tsdf->product_sequence = sequence;
  tsdf->tsdf_values.resize(24u, 0.25f);
  tsdf->weights.resize(24u, 5u);
  tsdf->flags.resize(24u, 1u);
  tsdf->mask_applied = masked;
  tsdf->robot_model_version = masked ? 3u : 0u;
  tsdf->mask_configuration_version = masked ? 4u : 0u;
  tsdf->source_view = 0u;
  tsdf->tsdf_normalized = true;
  tsdf->truncation_distance_m = 0.3f;
  esdf->schema_version = 1u;
  esdf->field_instance_id = "visualizer";
  esdf->grid = tsdf->grid;
  esdf->product_sequence = sequence;
  esdf->distances_m.resize(24u, 1.0f);
  esdf->flags.resize(24u, 1u);
  esdf->source_tsdf_sequence = sequence;
  esdf->cache_generation = 4u;
  esdf->mask_applied = masked;
  esdf->esdf_in_meters = true;
}

}  // namespace

TEST(FieldVisualizer, BuildsBoundedImmutableRawSnapshotWithRoiAndDecimation)
{
  tsdf_esdf_msgs::msg::TsdfProduct tsdf;
  tsdf_esdf_msgs::msg::EsdfProduct esdf;
  fillProducts(&tsdf, &esdf, 1u, false);
  tsdf_esdf_ros::RenderConfig config;
  config.channel = tsdf_esdf_ros::VisualizerChannel::kWeight;
  config.min_x = 1u;
  config.max_x = 3u;
  config.min_y = 0u;
  config.max_y = 2u;
  config.min_z = 0u;
  config.max_z = 1u;
  config.decimation = 2u;
  config.max_samples = 8u;
  const std::shared_ptr<const tsdf_esdf_ros::FieldRenderSnapshot> snapshot =
    tsdf_esdf_ros::makeRenderSnapshot(tsdf, esdf, config);
  ASSERT_EQ(snapshot->voxels->size(), 4u);
  EXPECT_FLOAT_EQ(snapshot->voxels->front().world_x, -0.25f);
  EXPECT_FLOAT_EQ(snapshot->voxels->front().world_y, 2.25f);
  EXPECT_FLOAT_EQ(snapshot->voxels->front().world_z, 3.25f);
  EXPECT_FLOAT_EQ(snapshot->voxels->front().scalar, 5.0f);
  tsdf.tsdf_values[0] = 99.0f;
  EXPECT_FLOAT_EQ(snapshot->voxels->front().scalar, 5.0f);
}

TEST(FieldVisualizer, SupportsMaskedViewColorsAndLatestOnlyReplacement)
{
  tsdf_esdf_msgs::msg::TsdfProduct tsdf;
  tsdf_esdf_msgs::msg::EsdfProduct esdf;
  fillProducts(&tsdf, &esdf, 1u, true);
  tsdf.flags[0] = static_cast<std::uint8_t>(tsdf_esdf::VoxelFlags::RobotMask);
  tsdf_esdf_msgs::msg::EsdfProduct masked_esdf = esdf;
  masked_esdf.flags[0] = tsdf.flags[0];
  tsdf_esdf_ros::RenderConfig config;
  config.view = tsdf_esdf_ros::VisualizerView::kMasked;
  config.max_x = 3u;
  config.max_y = 2u;
  config.max_z = 1u;
  config.max_samples = 24u;
  tsdf_esdf_ros::FieldVisualizerStore store;
  ASSERT_TRUE(store.replace(tsdf, masked_esdf, config));
  EXPECT_FLOAT_EQ(store.acquire()->voxels->front().color.r, 1.0f);
  EXPECT_FLOAT_EQ(store.acquire()->voxels->front().color.b, 1.0f);
  EXPECT_FALSE(store.replace(tsdf, masked_esdf, config));
  tsdf.product_sequence = 2u;
  masked_esdf.product_sequence = 2u;
  masked_esdf.source_tsdf_sequence = 2u;
  EXPECT_TRUE(store.replace(tsdf, masked_esdf, config));
  EXPECT_EQ(store.acquire()->product_sequence, 2u);
}

TEST(FieldVisualizer, UsesTsdfSupportWhenEsdfClassificationIsInvalid)
{
  tsdf_esdf_msgs::msg::TsdfProduct tsdf;
  tsdf_esdf_msgs::msg::EsdfProduct esdf;
  fillProducts(&tsdf, &esdf, 1u, false);
  esdf.flags[0] = static_cast<std::uint8_t>(tsdf_esdf::VoxelFlags::Invalid) |
                  static_cast<std::uint8_t>(tsdf_esdf::VoxelFlags::Unseen);
  tsdf.flags[0] = static_cast<std::uint8_t>(tsdf_esdf::VoxelFlags::Observed);
  tsdf.weights[0] = 2u;
  tsdf_esdf_ros::RenderConfig config;
  config.channel = tsdf_esdf_ros::VisualizerChannel::kEsdf;
  config.max_x = 3u;
  config.max_y = 2u;
  config.max_z = 1u;
  config.max_samples = 24u;
  const auto snapshot = tsdf_esdf_ros::makeRenderSnapshot(tsdf, esdf, config);
  ASSERT_EQ(snapshot->voxels->size(), 24u);
  EXPECT_EQ(
    snapshot->voxels->front().flags, static_cast<std::uint8_t>(tsdf_esdf::VoxelFlags::Invalid) |
                                       static_cast<std::uint8_t>(tsdf_esdf::VoxelFlags::Unseen));
}

TEST(FieldVisualizer, HidesZeroWeightUnseenSupport)
{
  tsdf_esdf_msgs::msg::TsdfProduct tsdf;
  tsdf_esdf_msgs::msg::EsdfProduct esdf;
  fillProducts(&tsdf, &esdf, 1u, false);
  tsdf.flags[0] = static_cast<std::uint8_t>(tsdf_esdf::VoxelFlags::Unseen);
  tsdf.weights[0] = 0u;
  tsdf_esdf_ros::RenderConfig config;
  config.channel = tsdf_esdf_ros::VisualizerChannel::kTsdf;
  config.max_x = 3u;
  config.max_y = 2u;
  config.max_z = 1u;
  config.max_samples = 24u;
  const auto snapshot = tsdf_esdf_ros::makeRenderSnapshot(tsdf, esdf, config);
  EXPECT_EQ(snapshot->voxels->size(), 23u);
}

TEST(FieldVisualizer, RejectsViewMismatchAndInvalidRoi)
{
  tsdf_esdf_msgs::msg::TsdfProduct tsdf;
  tsdf_esdf_msgs::msg::EsdfProduct esdf;
  fillProducts(&tsdf, &esdf, 1u, false);
  tsdf_esdf_ros::RenderConfig masked;
  masked.view = tsdf_esdf_ros::VisualizerView::kMasked;
  masked.max_x = 3u;
  masked.max_y = 2u;
  masked.max_z = 1u;
  EXPECT_THROW(tsdf_esdf_ros::makeRenderSnapshot(tsdf, esdf, masked), std::invalid_argument);
  tsdf_esdf_ros::RenderConfig invalid;
  invalid.max_x = 4u;
  invalid.max_y = 2u;
  invalid.max_z = 1u;
  EXPECT_THROW(tsdf_esdf_ros::makeRenderSnapshot(tsdf, esdf, invalid), std::invalid_argument);
}

TEST(FieldVisualizer, EnforcesRenderRateWithoutChangingProductAcceptance)
{
  tsdf_esdf_ros::RenderRateLimiter limiter(100u);
  builtin_interfaces::msg::Time stamp;
  stamp.sec = 1;
  stamp.nanosec = 0u;
  EXPECT_TRUE(limiter.allow(stamp));
  stamp.nanosec = 99u;
  EXPECT_FALSE(limiter.allow(stamp));
  stamp.nanosec = 100u;
  EXPECT_TRUE(limiter.allow(stamp));
}
