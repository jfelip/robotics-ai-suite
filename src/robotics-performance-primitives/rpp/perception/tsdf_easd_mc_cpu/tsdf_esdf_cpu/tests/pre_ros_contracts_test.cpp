// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <Eigen/Core>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <tsdf_esdf/esdf/esdf_calculator_euclidean.hpp>
#include <tsdf_esdf/field/voxel_flags.hpp>
#include <tsdf_esdf/snapshot/field_snapshot.hpp>
#include <tsdf_esdf/tsdf/packed_robot_mask.hpp>
#include <tsdf_esdf/tsdf/robot_mask_provider.hpp>
#include <vector>

namespace
{

class FixtureMaskProvider : public tsdf_esdf::RobotMaskProvider
{
public:
  explicit FixtureMaskProvider(std::size_t index) : calls(0u), index_(index) {}

  std::uint64_t modelVersion() const { return 17u; }

  tsdf_esdf::RobotMaskResult makeMask(
    const tsdf_esdf::Grid & grid, const tsdf_esdf::JointStateContract & state) const
  {
    assert(state.names.size() == state.positions.size());
    ++calls;
    tsdf_esdf::TsdfRobotMask mask(grid);
    mask.setMasked(index_, true);
    tsdf_esdf::RobotMaskResult result(mask);
    result.robot_model_version = modelVersion();
    result.mask_configuration_version = 23u;
    result.joint_state_timestamp_nanoseconds = state.timestamp_nanoseconds;
    result.joint_state_sequence = state.sequence;
    result.generated_timestamp_nanoseconds = state.timestamp_nanoseconds;
    return result;
  }

  mutable std::size_t calls;

private:
  std::size_t index_;
};

tsdf_esdf::FieldProductMetadata validMetadata(
  const tsdf_esdf::Grid & grid, std::size_t count, std::uint64_t configuration)
{
  tsdf_esdf::FieldProductMetadata metadata;
  metadata.source_frame_id = "camera_rig";
  metadata.grid_frame_id = grid.frameId();
  metadata.configuration_version = configuration;
  metadata.nx = grid.nx();
  metadata.ny = grid.ny();
  metadata.nz = grid.nz();
  metadata.voxel_size_m = grid.voxelSize();
  metadata.origin_m[0] = grid.origin().x();
  metadata.origin_m[1] = grid.origin().y();
  metadata.origin_m[2] = grid.origin().z();
  metadata.tsdf_count = count;
  metadata.weight_count = count;
  metadata.tsdf_flags_count = count;
  metadata.esdf_count = count;
  metadata.esdf_flags_count = count;
  return metadata;
}

}  // namespace

int main()
{
  using namespace tsdf_esdf;

  const Grid grid(2, 2, 2, 0.1f, Eigen::Vector3f::Zero(), "base_link");
  TsdfVolume tsdf(grid);
  EsdfVolume esdf(grid);
  Surface surface;
  const FieldSnapshot baseline(tsdf, esdf, surface);
  FieldProductMetadata metadata =
    validMetadata(grid, grid.voxelCount(), baseline.configurationVersion());
  metadata.sequence = 8u;
  metadata.timestamp_nanoseconds = 100u;
  metadata.camera_frame_ids.push_back("camera_0_optical");
  metadata.camera_timestamps_nanoseconds.push_back(100u);
  metadata.camera_sequences.push_back(8u);
  metadata.camera_calibration_version = 4u;
  metadata.robot_mask_applied = true;
  metadata.robot_model_version = 17u;
  metadata.mask_configuration_version = 23u;
  metadata.mask_joint_state_timestamp_nanoseconds = 99u;
  metadata.mask_joint_state_sequence = 7u;
  metadata.mask_generated_timestamp_nanoseconds = 100u;
  metadata.mask_sequence = 13u;
  const FieldSnapshot provenance_snapshot(tsdf, esdf, surface, metadata);
  assert(provenance_snapshot.metadata().robot_mask_applied);
  assert(provenance_snapshot.metadata().mask_configuration_version == 23u);
  assert(provenance_snapshot.metadata().mask_joint_state_sequence == 7u);
  assert(provenance_snapshot.metadata().mask_sequence == 13u);

  FieldProductMetadata invalid = metadata;
  invalid.robot_mask_applied = false;
  bool threw = false;
  try {
    const FieldSnapshot bad(tsdf, esdf, surface, invalid);
    (void)bad;
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  assert(threw);
  invalid = metadata;
  invalid.mask_configuration_version = 0u;
  threw = false;
  try {
    const FieldSnapshot bad(tsdf, esdf, surface, invalid);
    (void)bad;
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  assert(threw);

  const std::vector<std::uint8_t> packed = {0x89u};
  const TsdfRobotMask decoded = decodePackedRobotMask(grid, packed);
  assert(decoded.masked(0u));
  assert(decoded.masked(3u));
  assert(decoded.masked(7u));
  assert(decoded.maskedCount() == 3u);
  const Grid odd_grid(3, 1, 1, 0.1f, Eigen::Vector3f::Zero(), "base_link");
  const TsdfRobotMask odd_mask = decodePackedRobotMask(odd_grid, {0x05u});
  assert(odd_mask.masked(0u) && !odd_mask.masked(1u) && odd_mask.masked(2u));
  threw = false;
  try {
    const TsdfRobotMask bad = decodePackedRobotMask(odd_grid, {0x85u});
    (void)bad;
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  assert(threw);

  const std::size_t seed = grid.index(0, 0, 0);
  const std::size_t neighbor = grid.index(1, 0, 0);
  tsdf.weightData()[seed] = 1u;
  tsdf.tsdfData()[seed] = 0.0f;
  tsdf.flagsData()[seed] = VoxelFlags::Observed;
  tsdf.weightData()[neighbor] = 1u;
  tsdf.flagsData()[neighbor] = VoxelFlags::Observed;
  EsdfCalculatorEuclidean().calculate(tsdf, &esdf);
  const float baseline_neighbor_distance = esdf.esdf(neighbor);
  FixtureMaskProvider provider(seed);
  JointStateContract state;
  state.names.push_back("joint");
  state.positions.push_back(0.0);
  state.timestamp_nanoseconds = 500u;
  state.sequence = 12u;
  RobotMaskApplicationStats stats;
  applyRobotMaskIfEnabled(false, &provider, state, &tsdf, &stats);
  assert(provider.calls == 0u && stats.provider_calls == 0u);
  assert(VoxelFlags::has(tsdf.flags(seed), VoxelFlags::Observed));
  applyRobotMaskIfEnabled(true, &provider, state, &tsdf, &stats);
  assert(provider.calls == 1u && stats.provider_calls == 1u);
  assert(stats.mask_applications == 1u);
  assert(VoxelFlags::has(tsdf.flags(seed), VoxelFlags::RobotMask));
  EsdfCalculatorEuclidean().calculate(tsdf, &esdf);
  assert(VoxelFlags::has(esdf.flags(seed), VoxelFlags::Invalid));
  assert(std::fabs(esdf.esdf(neighbor) - baseline_neighbor_distance) > 1.0e-6f);

  return 0;
}
