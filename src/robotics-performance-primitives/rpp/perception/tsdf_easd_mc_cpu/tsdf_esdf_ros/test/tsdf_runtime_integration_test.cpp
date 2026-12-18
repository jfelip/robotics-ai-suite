// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <Eigen/Core>
#include <cstdint>
#include <tsdf_esdf/esdf/esdf_calculator_wavefront.hpp>
#include <tsdf_esdf/field/configuration_fingerprint.hpp>
#include <tsdf_esdf/field/esdf_volume.hpp>
#include <tsdf_esdf/field/tsdf_volume.hpp>
#include <tsdf_esdf/geometry/grid.hpp>
#include <tsdf_esdf/input/camera_model.hpp>
#include <tsdf_esdf/input/depth_image.hpp>
#include <tsdf_esdf/snapshot/field_snapshot.hpp>
#include <tsdf_esdf/surface/surface.hpp>
#include <tsdf_esdf/tsdf/tsdf_multiview_fusion.hpp>
#include <tsdf_esdf_ros/field_stream_runtime.hpp>
#include <vector>

namespace
{

tsdf_esdf::FieldSnapshot makeIntegratedSnapshot(
  const tsdf_esdf::Grid & grid, std::uint64_t sequence)
{
  std::vector<tsdf_esdf::DepthImage> depths;
  std::vector<tsdf_esdf::CameraModel> cameras;
  for (std::size_t camera_index = 0u; camera_index < 4u; ++camera_index) {
    const std::string frame = "camera_" + std::to_string(camera_index);
    tsdf_esdf::DepthImage depth(8, 8, 0.001f);
    for (int v = 0; v < depth.height(); ++v) {
      for (int u = 0; u < depth.width(); ++u) {
        depth.set(u, v, 1000u);
      }
    }
    depth.setFrameId(frame);
    depth.setSequence(sequence);
    depth.setTimestampNanoseconds(1000000000u + sequence);
    tsdf_esdf::CameraModel camera(8, 8, 4.0f, 4.0f, 3.5f, 3.5f, tsdf_esdf::Transform::identity());
    camera.setOpticalFrameId(frame);
    camera.setBaseFrameId(grid.frameId());
    depths.push_back(depth);
    cameras.push_back(camera);
  }

  tsdf_esdf::TsdfVolume raw(grid);
  tsdf_esdf::TsdfVolume confirmed(grid);
  tsdf_esdf::EsdfVolume esdf(grid);
  tsdf_esdf::TsdfMultiViewFusion fusion(0.2f);
  EXPECT_GT(fusion.integrateSnapshot(depths, cameras, &raw, &confirmed).confirmed_voxels, 0u);
  tsdf_esdf::EsdfCalculatorWavefront calculator(0.0f);
  calculator.calculate(confirmed, &esdf);

  tsdf_esdf::FieldProductMetadata metadata;
  metadata.sequence = sequence;
  metadata.timestamp_nanoseconds = 1000000000u + sequence;
  metadata.source_frame_id = grid.frameId();
  metadata.grid_frame_id = grid.frameId();
  metadata.configuration_version = tsdf_esdf::gridConfigurationFingerprint(grid);
  metadata.camera_calibration_version = 1u;
  metadata.nx = grid.nx();
  metadata.ny = grid.ny();
  metadata.nz = grid.nz();
  metadata.voxel_size_m = grid.voxelSize();
  metadata.origin_m = {{grid.origin().x(), grid.origin().y(), grid.origin().z()}};
  metadata.camera_frame_ids = {"camera_0", "camera_1", "camera_2", "camera_3"};
  metadata.camera_timestamps_nanoseconds = {1000000001u, 1000000001u, 1000000001u, 1000000001u};
  metadata.camera_sequences = {sequence, sequence, sequence, sequence};
  metadata.tsdf_count = grid.voxelCount();
  metadata.weight_count = grid.voxelCount();
  metadata.tsdf_flags_count = grid.voxelCount();
  metadata.esdf_count = grid.voxelCount();
  metadata.esdf_flags_count = grid.voxelCount();
  return tsdf_esdf::FieldSnapshot(confirmed, esdf, tsdf_esdf::Surface(), metadata);
}

}  // namespace

TEST(TsdfRuntimeIntegration, FusesCalculatesAndPublishesOwnedSnapshot)
{
  const tsdf_esdf::Grid grid(8, 8, 8, 0.1f, Eigen::Vector3f(-0.4f, -0.4f, 0.2f), "map");
  tsdf_esdf_ros::OwnedFieldStreamRuntime runtime;
  std::uint64_t published_sequence = 0u;
  runtime.configure(
    grid, 1u, 0.2f,
    [&published_sequence](
      const tsdf_esdf_msgs::msg::TsdfProduct & tsdf,
      const tsdf_esdf_msgs::msg::EsdfProduct & esdf) {
      published_sequence = tsdf.product_sequence;
      EXPECT_EQ(tsdf.product_sequence, esdf.source_tsdf_sequence);
    });
  runtime.activate();
  builtin_interfaces::msg::Time stamp;
  stamp.sec = 1;
  ASSERT_TRUE(runtime.process(makeIntegratedSnapshot(grid, 7u), "field", stamp))
    << runtime.lastError();
  EXPECT_EQ(published_sequence, 7u);
  EXPECT_EQ(runtime.publishedCount(), 1u);
  EXPECT_EQ(runtime.droppedCount(), 0u);
}
