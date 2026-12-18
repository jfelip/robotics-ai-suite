// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <tsdf_esdf_ros/product_validation.hpp>

namespace
{

void makeValidPair(tsdf_esdf_msgs::msg::TsdfProduct * tsdf, tsdf_esdf_msgs::msg::EsdfProduct * esdf)
{
  tsdf->schema_version = 1u;
  esdf->schema_version = 1u;
  tsdf->grid.schema_version = 1u;
  esdf->grid.schema_version = 1u;
  tsdf->grid.flag_layout_version = 1u;
  esdf->grid.flag_layout_version = 1u;
  tsdf->grid.nx = esdf->grid.nx = 1u;
  tsdf->grid.ny = esdf->grid.ny = 1u;
  tsdf->grid.nz = esdf->grid.nz = 1u;
  tsdf->grid.voxel_size_m = esdf->grid.voxel_size_m = 0.1f;
  tsdf->grid.frame_id = esdf->grid.frame_id = "base";
  tsdf->grid.configuration_id = esdf->grid.configuration_id = 7u;
  tsdf->grid.cache_generation = esdf->grid.cache_generation = 2u;
  tsdf->grid.configuration_commit_sequence = esdf->grid.configuration_commit_sequence = 7u;
  tsdf->field_instance_id = esdf->field_instance_id = "live_camera_field";
  tsdf->product_sequence = esdf->product_sequence = 3u;
  tsdf->tsdf_normalized = true;
  tsdf->truncation_distance_m = 0.2f;
  esdf->source_tsdf_sequence = 3u;
  esdf->cache_generation = 2u;
  esdf->esdf_in_meters = true;
  tsdf->tsdf_values = {0.0f};
  tsdf->weights = {1u};
  tsdf->flags = {0u};
  esdf->distances_m = {0.0f};
  esdf->flags = {0u};
  tsdf->provenance.capture_sequence = 3u;
  esdf->provenance.capture_sequence = 3u;
  tsdf->provenance.provider_instance_id = 9u;
  esdf->provenance.provider_instance_id = 9u;
  tsdf->provenance.capture_sequence_epoch = 2u;
  esdf->provenance.capture_sequence_epoch = 2u;
  tsdf->provenance.tf_snapshot_sequence = 3u;
  esdf->provenance.tf_snapshot_sequence = 3u;
  tsdf->provenance.calibration_generation = 4u;
  esdf->provenance.calibration_generation = 4u;
}

}  // namespace

TEST(LiveProductCompleteness, AcceptsDeclaredTsdfEsdfPair)
{
  tsdf_esdf_msgs::msg::TsdfProduct tsdf;
  tsdf_esdf_msgs::msg::EsdfProduct esdf;
  makeValidPair(&tsdf, &esdf);
  EXPECT_TRUE(tsdf_esdf_ros::validDeclaredLiveProduct(tsdf, esdf, 1u));
}

TEST(LiveProductCompleteness, RejectsMissingProvenance)
{
  tsdf_esdf_msgs::msg::TsdfProduct tsdf;
  tsdf_esdf_msgs::msg::EsdfProduct esdf;
  makeValidPair(&tsdf, &esdf);
  tsdf.provenance.tf_snapshot_sequence = 0u;
  EXPECT_FALSE(tsdf_esdf_ros::validDeclaredLiveProduct(tsdf, esdf, 1u));
}
