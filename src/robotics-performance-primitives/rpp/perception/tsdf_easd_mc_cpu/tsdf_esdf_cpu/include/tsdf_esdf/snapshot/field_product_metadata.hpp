// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_SNAPSHOT_FIELD_PRODUCT_METADATA_HPP
#define TSDF_ESDF_SNAPSHOT_FIELD_PRODUCT_METADATA_HPP

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <tsdf_esdf/tsdf/robot_mask_result.hpp>
#include <vector>

namespace tsdf_esdf
{

struct FieldProductMetadata
{
  static const std::uint32_t kSchemaVersion = 2u;
  static const std::uint8_t kFlagLayoutVersion = 1u;

  std::uint32_t schema_version = kSchemaVersion;
  std::uint64_t sequence = 0u;
  std::uint64_t provider_instance_id = 0u;
  std::uint64_t capture_sequence_epoch = 0u;
  std::uint64_t tf_snapshot_sequence = 0u;
  std::uint64_t timestamp_nanoseconds = 0u;
  std::string source_frame_id;
  std::vector<std::string> camera_frame_ids;
  std::vector<std::uint64_t> camera_timestamps_nanoseconds;
  std::vector<std::uint64_t> camera_sequences;
  std::string grid_frame_id;
  std::uint64_t configuration_version = 0u;
  std::uint64_t camera_calibration_version = 0u;
  std::uint64_t robot_model_version = 0u;
  bool robot_mask_applied = false;
  std::uint64_t mask_configuration_version = 0u;
  std::uint64_t mask_joint_state_timestamp_nanoseconds = 0u;
  std::uint64_t mask_joint_state_sequence = 0u;
  std::uint64_t mask_generated_timestamp_nanoseconds = 0u;
  std::uint64_t mask_sequence = 0u;

  int nx = 0;
  int ny = 0;
  int nz = 0;
  float voxel_size_m = 0.0f;
  std::array<float, 3> origin_m{{0.0f, 0.0f, 0.0f}};

  std::size_t tsdf_count = 0u;
  std::size_t weight_count = 0u;
  std::size_t tsdf_flags_count = 0u;
  std::size_t esdf_count = 0u;
  std::size_t esdf_flags_count = 0u;
  std::size_t surface_vertex_count = 0u;
  std::size_t surface_triangle_count = 0u;

  // TSDF is normalized and ESDF is measured in meters. These are part of the
  // product contract rather than assumptions made by a consumer.
  bool tsdf_normalized = true;
  bool esdf_in_meters = true;
  std::uint8_t flag_layout_version = kFlagLayoutVersion;
};

inline void applyRobotMaskProvenance(
  const RobotMaskResult & result, FieldProductMetadata * metadata)
{
  if (metadata == 0) {
    return;
  }
  metadata->robot_mask_applied = true;
  metadata->robot_model_version = result.robot_model_version;
  metadata->mask_configuration_version = result.mask_configuration_version;
  metadata->mask_joint_state_timestamp_nanoseconds = result.joint_state_timestamp_nanoseconds;
  metadata->mask_joint_state_sequence = result.joint_state_sequence;
  metadata->mask_generated_timestamp_nanoseconds = result.generated_timestamp_nanoseconds;
  metadata->mask_sequence = result.sequence;
}

}  // namespace tsdf_esdf

#endif