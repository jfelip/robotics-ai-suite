// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <Eigen/Core>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <tsdf_esdf/field/voxel_flags.hpp>
#include <tsdf_esdf/input/camera_model.hpp>
#include <tsdf_esdf/snapshot/field_snapshot.hpp>

namespace
{

tsdf_esdf::FieldProductMetadata metadataFor(
  const tsdf_esdf::Grid & grid, std::size_t count, std::size_t vertices)
{
  tsdf_esdf::FieldProductMetadata metadata;
  metadata.sequence = 42u;
  metadata.timestamp_nanoseconds = 123456789u;
  metadata.source_frame_id = "camera_rig";
  metadata.camera_frame_ids = {"camera_0_optical", "camera_1_optical"};
  metadata.camera_timestamps_nanoseconds = {123456789u, 123456790u};
  metadata.camera_sequences = {42u, 42u};
  metadata.camera_calibration_version = 3u;
  metadata.robot_model_version = 5u;
  metadata.grid_frame_id = "base_link";
  metadata.nx = grid.nx();
  metadata.ny = grid.ny();
  metadata.nz = grid.nz();
  metadata.voxel_size_m = grid.voxelSize();
  for (int component = 0; component < 3; ++component) {
    metadata.origin_m[static_cast<std::size_t>(component)] = grid.origin()[component];
  }
  metadata.tsdf_count = count;
  metadata.weight_count = count;
  metadata.tsdf_flags_count = count;
  metadata.esdf_count = count;
  metadata.esdf_flags_count = count;
  metadata.surface_vertex_count = vertices;
  metadata.surface_triangle_count = vertices / 3u;
  return metadata;
}

}  // namespace

int main()
{
  using namespace tsdf_esdf;
  const Grid grid(2, 2, 1, 0.1f, Eigen::Vector3f(0.2f, -0.1f, 0.0f), "base_link");
  TsdfVolume tsdf(grid);
  EsdfVolume esdf(grid);
  Surface surface;
  surface.addTriangle(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitX(), Eigen::Vector3f::UnitY());

  FieldProductMetadata metadata = metadataFor(grid, grid.voxelCount(), surface.vertexCount());
  metadata.configuration_version = FieldSnapshot(tsdf, esdf, surface).configurationVersion();
  const FieldSnapshot snapshot(tsdf, esdf, surface, metadata);

  assert(snapshot.metadata().sequence == 42u);
  assert(snapshot.metadata().timestamp_nanoseconds == 123456789u);
  assert(snapshot.metadata().source_frame_id == "camera_rig");
  assert(snapshot.metadata().camera_frame_ids.size() == 2u);
  assert(snapshot.metadata().camera_calibration_version == 3u);
  assert(snapshot.metadata().robot_model_version == 5u);
  assert(snapshot.metadata().grid_frame_id == "base_link");
  assert(snapshot.metadata().nx == grid.nx());
  assert(snapshot.metadata().ny == grid.ny());
  assert(snapshot.metadata().nz == grid.nz());
  assert(std::fabs(snapshot.metadata().voxel_size_m - 0.1f) < 1e-6f);
  assert(snapshot.metadata().tsdf_count == grid.voxelCount());
  assert(snapshot.metadata().weight_count == grid.voxelCount());
  assert(snapshot.metadata().tsdf_flags_count == grid.voxelCount());
  assert(snapshot.metadata().esdf_count == grid.voxelCount());
  assert(snapshot.metadata().esdf_flags_count == grid.voxelCount());
  assert(snapshot.metadata().surface_vertex_count == 3u);
  assert(snapshot.metadata().surface_triangle_count == 1u);
  assert(snapshot.metadata().tsdf_normalized);
  assert(snapshot.metadata().esdf_in_meters);
  assert(snapshot.metadata().flag_layout_version == FieldProductMetadata::kFlagLayoutVersion);

  tsdf.flagsData()[0] = VoxelFlags::Observed | VoxelFlags::NearSurface;
  esdf.flagsData()[0] = VoxelFlags::Occupied;
  assert(VoxelFlags::has(tsdf.flags(0u), VoxelFlags::Observed));
  assert(VoxelFlags::has(tsdf.flags(0u), VoxelFlags::NearSurface));
  assert(VoxelFlags::has(esdf.flags(0u), VoxelFlags::Occupied));

  FieldProductMetadata bad = metadata;
  bad.esdf_count = 0u;
  bool threw = false;
  try {
    const FieldSnapshot invalid(tsdf, esdf, surface, bad);
    (void)invalid;
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  assert(threw);

  bad = metadata;
  bad.tsdf_normalized = false;
  threw = false;
  try {
    const FieldSnapshot invalid(tsdf, esdf, surface, bad);
    (void)invalid;
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  assert(threw);

  bad = metadata;
  bad.nx = 99;
  threw = false;
  try {
    const FieldSnapshot invalid(tsdf, esdf, surface, bad);
    (void)invalid;
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  assert(threw);

  bad = metadata;
  bad.source_frame_id.clear();
  threw = false;
  try {
    const FieldSnapshot invalid(tsdf, esdf, surface, bad);
    (void)invalid;
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  assert(threw);

  bad = metadata;
  bad.voxel_size_m = std::numeric_limits<float>::quiet_NaN();
  threw = false;
  try {
    const FieldSnapshot invalid(tsdf, esdf, surface, bad);
    (void)invalid;
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  assert(threw);

  bad = metadata;
  bad.grid_frame_id = "odom";
  threw = false;
  try {
    const FieldSnapshot invalid(tsdf, esdf, surface, bad);
    (void)invalid;
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  assert(threw);

  const Grid wrong_frame_grid(2, 2, 1, 0.1f, Eigen::Vector3f(0.2f, -0.1f, 0.0f), "odom");
  EsdfVolume wrong_frame_esdf(wrong_frame_grid);
  threw = false;
  try {
    const FieldSnapshot invalid(tsdf, wrong_frame_esdf, surface);
    (void)invalid;
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  assert(threw);

  CameraModel camera(4, 3, 2.0f, 2.0f, 1.5f, 1.0f, Transform(Eigen::Isometry3f::Identity()));
  camera.setOpticalFrameId("depth_optical");
  camera.setBaseFrameId("base_link");
  camera.validateForGrid("base_link");
  threw = false;
  try {
    camera.validateForGrid("odom");
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  assert(threw);

  std::cout << "Wave 18 product contract tests passed\n";
  return 0;
}