// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <Eigen/Core>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <tsdf_esdf/field/borrowed_field_scope.hpp>
#include <tsdf_esdf/field/configuration_fingerprint.hpp>
#include <tsdf_esdf/geometry/grid.hpp>
#include <tsdf_esdf/snapshot/field_product_metadata.hpp>
#include <tsdf_esdf/snapshot/field_snapshot.hpp>
#include <tsdf_esdf/surface/surface.hpp>
#include <tsdf_esdf_ros/product_storage.hpp>
#include <tsdf_esdf_ros/product_validation.hpp>

TEST(ProductStorage, OwnedBuffersAndValidation)
{
  using namespace tsdf_esdf;
  using namespace tsdf_esdf_ros;

  const Grid grid(2, 2, 1, 0.1f, Eigen::Vector3f::Zero(), "map");
  OwnedProductStorage storage;
  storage.prepare(grid);
  EXPECT_TRUE(storage.prepared());
  EXPECT_FALSE(storage.committed());
  EXPECT_EQ(storage.size(), grid.voxelCount());

  {
    OwnedProductStorage::WriteSession write = storage.beginWrite();
    populateGridMetadata(grid, &write.tsdf().grid);
    write.tsdf().grid.configuration_id = 1u;
    write.tsdf().grid.cache_generation = 1u;
    write.tsdf().grid.configuration_commit_sequence = 1u;
    write.esdf().grid = write.tsdf().grid;
    write.tsdf().tsdf_normalized = true;
    write.tsdf().truncation_distance_m = 0.2f;
    write.tsdf().schema_version = 1u;
    write.esdf().esdf_in_meters = true;
    write.esdf().schema_version = 1u;
    write.esdf().source_tsdf_sequence = 1u;
    write.esdf().cache_generation = 1u;
    write.tsdf().field_instance_id = "test-field";
    write.esdf().field_instance_id = "test-field";
    write.tsdf().product_sequence = 1u;
    write.esdf().product_sequence = 1u;

    withBorrowedFields(
      grid, write.tsdfView(), write.esdfView(), [](TsdfVolume & tsdf, EsdfVolume & esdf) {
        tsdf.tsdfData()[0] = -0.5f;
        tsdf.weightData()[0] = 4u;
        esdf.esdfData()[0] = 0.25f;
      });
    write.commit();
  }
  EXPECT_TRUE(storage.committed());
  EXPECT_TRUE(validGrid(storage.tsdf().grid));
  EXPECT_TRUE(validGrid(storage.esdf().grid));
  EXPECT_TRUE(validTsdfArrays(storage.tsdf(), grid.voxelCount()));
  EXPECT_TRUE(validEsdfArrays(storage.esdf(), grid.voxelCount()));
  EXPECT_NEAR(storage.tsdf().tsdf_values[0], -0.5f, 1e-6f);
  EXPECT_EQ(storage.tsdf().weights[0], 4u);
  EXPECT_NEAR(storage.esdf().distances_m[0], 0.25f, 1e-6f);
  EXPECT_THROW(storage.beginWrite(), std::logic_error);

  OwnedProductStorage discarded;
  discarded.prepare(grid);
  {
    OwnedProductStorage::WriteSession write = discarded.beginWrite();
    write.tsdf().tsdf_normalized = true;
  }
  EXPECT_FALSE(discarded.committed());

  bool rejected = false;
  try {
    OwnedProductStorage too_large;
    too_large.prepare(Grid(513, 1, 1, 0.1f, Eigen::Vector3f::Zero()));
  } catch (const std::invalid_argument &) {
    rejected = true;
  }
  EXPECT_TRUE(rejected);
}

TEST(ProductValidation, RejectsMalformedBoundsAndPayloads)
{
  using namespace tsdf_esdf_ros;
  using tsdf_esdf_msgs::msg::EsdfProduct;
  using tsdf_esdf_msgs::msg::GridMetadata;
  using tsdf_esdf_msgs::msg::TsdfProduct;

  GridMetadata grid;
  grid.schema_version = 1u;
  grid.nx = 2u;
  grid.ny = 1u;
  grid.nz = 1u;
  grid.voxel_size_m = 0.1f;
  grid.origin_m.x = 0.0;
  grid.origin_m.y = 0.0;
  grid.origin_m.z = 0.0;
  grid.frame_id = "map";
  grid.configuration_id = 1u;
  grid.cache_generation = 1u;
  grid.configuration_commit_sequence = 1u;
  grid.flag_layout_version = 1u;

  TsdfProduct tsdf;
  tsdf.schema_version = 1u;
  tsdf.field_instance_id = "field";
  tsdf.grid = grid;
  tsdf.product_sequence = 1u;
  tsdf.tsdf_values = {0.0f, 0.5f};
  tsdf.weights = {1u, 2u};
  tsdf.flags = {0u, 0u};
  tsdf.tsdf_normalized = true;
  tsdf.truncation_distance_m = 0.2f;

  EsdfProduct esdf;
  esdf.schema_version = 1u;
  esdf.field_instance_id = "field";
  esdf.grid = grid;
  esdf.product_sequence = 1u;
  esdf.source_tsdf_sequence = 1u;
  esdf.cache_generation = 1u;
  esdf.distances_m = {0.0f, 0.5f};
  esdf.flags = {0u, 0u};
  esdf.esdf_in_meters = true;

  std::size_t count = 0u;
  EXPECT_TRUE(checkedVoxelCount(grid, &count));
  EXPECT_EQ(count, 2u);
  EXPECT_TRUE(validProductPair(tsdf, esdf, count));

  TsdfProduct wrong_length = tsdf;
  wrong_length.weights.pop_back();
  EXPECT_FALSE(validTsdfArrays(wrong_length, count));

  TsdfProduct nonfinite = tsdf;
  nonfinite.tsdf_values[0] = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(validTsdfArrays(nonfinite, count));

  TsdfProduct unknown_flag = tsdf;
  unknown_flag.flags[0] = 0x80u;
  EXPECT_FALSE(validTsdfArrays(unknown_flag, count));

  EsdfProduct nan_distance = esdf;
  nan_distance.distances_m[0] = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(validEsdfArrays(nan_distance, count));

  EsdfProduct allowed_infinity = esdf;
  allowed_infinity.distances_m[0] = std::numeric_limits<float>::infinity();
  EXPECT_TRUE(validEsdfArrays(allowed_infinity, count));

  GridMetadata oversized = grid;
  oversized.nx = 513u;
  EXPECT_FALSE(checkedVoxelCount(oversized, &count));
  oversized = grid;
  oversized.nx = 512u;
  oversized.ny = 512u;
  oversized.nz = 33u;
  EXPECT_FALSE(checkedVoxelCount(oversized, &count));

  EsdfProduct mismatched = esdf;
  mismatched.source_tsdf_sequence = 2u;
  EXPECT_FALSE(validProductPair(tsdf, mismatched, count));
}

TEST(ProductStorage, ConvertsSnapshotIntoFinalOwnedArrays)
{
  using namespace tsdf_esdf;
  using namespace tsdf_esdf_ros;

  const Grid grid(2, 1, 1, 0.1f, Eigen::Vector3f::Zero(), "map");
  TsdfVolume tsdf(grid);
  EsdfVolume esdf(grid);
  tsdf.tsdfData()[0] = -0.25f;
  tsdf.tsdfData()[1] = 0.75f;
  tsdf.weightData()[0] = 3u;
  tsdf.weightData()[1] = 5u;
  tsdf.flagsData()[0] = 1u;
  tsdf.flagsData()[1] = 2u;
  esdf.esdfData()[0] = 0.1f;
  esdf.esdfData()[1] = std::numeric_limits<float>::infinity();
  esdf.flagsData()[0] = 1u;
  esdf.flagsData()[1] = 2u;

  Surface surface;
  surface.addTriangle(
    Eigen::Vector3f::Zero(), Eigen::Vector3f(1.0f, 0.0f, 0.0f), Eigen::Vector3f(0.0f, 1.0f, 0.0f));

  FieldProductMetadata metadata;
  metadata.sequence = 17u;
  metadata.timestamp_nanoseconds = 1230000000ull;
  metadata.source_frame_id = "camera_rig";
  metadata.grid_frame_id = "map";
  metadata.configuration_version = gridConfigurationFingerprint(grid);
  metadata.camera_calibration_version = 4u;
  metadata.nx = 2;
  metadata.ny = 1;
  metadata.nz = 1;
  metadata.voxel_size_m = 0.1f;
  metadata.origin_m = {{0.0f, 0.0f, 0.0f}};
  metadata.tsdf_count = 2u;
  metadata.weight_count = 2u;
  metadata.tsdf_flags_count = 2u;
  metadata.esdf_count = 2u;
  metadata.esdf_flags_count = 2u;
  metadata.surface_vertex_count = 3u;
  metadata.surface_triangle_count = 1u;
  metadata.camera_frame_ids.push_back("camera_0");
  metadata.camera_timestamps_nanoseconds.push_back(1220000000ull);
  metadata.camera_sequences.push_back(9u);

  const FieldSnapshot snapshot(tsdf, esdf, surface, metadata);
  OwnedProductStorage storage;
  storage.prepare(grid);
  builtin_interfaces::msg::Time stamp;
  stamp.sec = 1;
  stamp.nanosec = 230000000u;
  {
    OwnedProductStorage::WriteSession write = storage.beginWrite();
    write.populateFromSnapshot(snapshot, "field-17", 8u, 0.2f, stamp);
    write.commit();
  }

  EXPECT_TRUE(storage.committed());
  EXPECT_TRUE(validProductPair(storage.tsdf(), storage.esdf(), 2u));
  EXPECT_EQ(storage.tsdf().schema_version, limits::kSchemaVersion);
  EXPECT_EQ(storage.tsdf().product_sequence, 17u);
  EXPECT_EQ(storage.tsdf().grid.configuration_id, gridConfigurationFingerprint(grid));
  EXPECT_EQ(storage.tsdf().provenance.rig_id, "camera_rig");
  EXPECT_EQ(storage.tsdf().provenance.calibration_generation, 4u);
  EXPECT_NEAR(storage.tsdf().tsdf_values[0], -0.25f, 1e-6f);
  EXPECT_EQ(storage.tsdf().weights[1], 5u);
  EXPECT_TRUE(std::isinf(storage.esdf().distances_m[1]));
}
