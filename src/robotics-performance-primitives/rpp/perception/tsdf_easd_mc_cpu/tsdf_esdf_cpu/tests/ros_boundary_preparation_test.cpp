// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <cassert>
#include <cmath>
#include <tsdf_esdf/esdf/esdf_calculator_euclidean.hpp>
#include <tsdf_esdf/field/configuration_fingerprint.hpp>
#include <tsdf_esdf/field/tsdf_volume.hpp>
#include <tsdf_esdf/field/voxel_flags.hpp>
#include <tsdf_esdf/geometry/grid.hpp>
#include <tsdf_esdf/input/depth_image.hpp>
#include <tsdf_esdf/snapshot/field_product_metadata.hpp>
#include <tsdf_esdf/snapshot/field_snapshot.hpp>
#include <tsdf_esdf/surface/surface.hpp>
#include <tsdf_esdf/tsdf/robot_mask_provider.hpp>
#include <tsdf_esdf/tsdf/robot_mask_result.hpp>
#include <tsdf_esdf/tsdf/tsdf_robot_mask.hpp>

int main()
{
  using namespace tsdf_esdf;

  const Grid grid(4, 3, 2, 0.05f, Eigen::Vector3f(-0.1f, -0.2f, 0.0f), "base_link");
  assert(grid.index(1, 0, 0) == 1u);
  assert(grid.index(0, 1, 0) == 4u);
  assert(grid.index(0, 0, 1) == 12u);
  assert(
    (grid.voxelCenter(0, 0, 0) - Eigen::Vector3f(-0.075f, -0.175f, 0.025f)).squaredNorm() < 1e-12f);

  TsdfVolume raw_tsdf(grid);
  const std::size_t seed = grid.index(1, 1, 0);
  raw_tsdf.tsdfData()[seed] = 0.0f;
  raw_tsdf.weightData()[seed] = 1u;
  raw_tsdf.flagsData()[seed] = VoxelFlags::Observed;

  EsdfVolume raw_esdf(grid);
  EsdfCalculatorEuclidean(0.0f).calculate(raw_tsdf, &raw_esdf);
  assert(!VoxelFlags::has(raw_tsdf.flags(seed), VoxelFlags::RobotMask));
  assert(!VoxelFlags::has(raw_esdf.flags(seed), VoxelFlags::RobotMask));

  const FieldSnapshot baseline(raw_tsdf, raw_esdf, Surface());
  FieldProductMetadata metadata = baseline.metadata();
  metadata.source_frame_id = "base_link";
  metadata.grid_frame_id = "base_link";
  metadata.sequence = 7u;
  metadata.timestamp_nanoseconds = 1000000u;
  metadata.camera_frame_ids.push_back("depth_0_optical_frame");
  metadata.camera_timestamps_nanoseconds.push_back(1000000u);
  metadata.camera_sequences.push_back(7u);
  metadata.camera_calibration_version = 3u;
  metadata.robot_model_version = 0u;
  const FieldSnapshot snapshot(raw_tsdf, raw_esdf, Surface(), metadata);
  assert(snapshot.metadata().camera_frame_ids.size() == 1u);
  assert(snapshot.metadata().robot_model_version == 0u);

  TsdfVolume masked_tsdf(grid);
  masked_tsdf.tsdfData()[seed] = raw_tsdf.tsdf(seed);
  masked_tsdf.weightData()[seed] = raw_tsdf.weight(seed);
  masked_tsdf.flagsData()[seed] = raw_tsdf.flags(seed);
  TsdfRobotMask mask(grid);
  mask.setMasked(seed, true);
  mask.apply(&masked_tsdf);
  assert(VoxelFlags::has(masked_tsdf.flags(seed), VoxelFlags::RobotMask));
  assert(!VoxelFlags::has(raw_tsdf.flags(seed), VoxelFlags::RobotMask));

  const CameraModel camera(8, 6, 5.0f, 5.0f, 3.5f, 2.5f, Transform::identity());
  DepthImage depth(8, 6, 0.001f);
  depth.setFrameId("depth_optical");
  ConfigurationFingerprintInput fingerprint_input(grid);
  fingerprint_input.tsdf_truncation_distance_m = 0.12f;
  fingerprint_input.esdf_surface_threshold = 0.05f;
  fingerprint_input.cameras.push_back(camera);
  fingerprint_input.depth_formats.push_back(depth);
  const std::uint64_t fingerprint = configurationFingerprint(fingerprint_input);
  assert(fingerprint == configurationFingerprint(fingerprint_input));
  fingerprint_input.robot_mask_padding_m = 0.01f;
  assert(fingerprint != configurationFingerprint(fingerprint_input));

  RobotMaskResult mask_result(mask);
  mask_result.robot_model_version = 9u;
  mask_result.joint_state_timestamp_nanoseconds = 1000000u;
  assert(mask_result.mask.grid().frameId() == grid.frameId());

  class CountingProvider : public RobotMaskProvider
  {
  public:
    mutable std::size_t calls = 0u;
    std::uint64_t modelVersion() const { return 9u; }
    RobotMaskResult makeMask(const Grid & provider_grid, const JointStateContract & state) const
    {
      ++calls;
      RobotMaskResult result{TsdfRobotMask(provider_grid)};
      result.robot_model_version = modelVersion();
      result.mask_configuration_version = 1u;
      result.joint_state_timestamp_nanoseconds = state.timestamp_nanoseconds;
      result.joint_state_sequence = state.sequence;
      return result;
    }
  } provider;
  TsdfVolume no_mask_volume(grid);
  RobotMaskApplicationStats mask_stats;
  applyRobotMaskIfEnabled(false, &provider, JointStateContract(), &no_mask_volume, &mask_stats);
  assert(provider.calls == 0u);
  assert(mask_stats.provider_calls == 0u);
  assert(mask_stats.mask_applications == 0u);
  applyRobotMaskIfEnabled(true, &provider, JointStateContract(), &no_mask_volume, &mask_stats);
  assert(provider.calls == 1u);
  assert(mask_stats.provider_calls == 1u);
  assert(mask_stats.mask_applications == 1u);

  return 0;
}
