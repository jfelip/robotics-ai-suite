// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_ROS_SNAPSHOT_MANIFEST_CONTRACT_HPP
#define TSDF_ESDF_ROS_SNAPSHOT_MANIFEST_CONTRACT_HPP

#include <cstddef>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tsdf_esdf_msgs/msg/snapshot_manifest.hpp>
#include <tsdf_esdf_ros/input_mapping.hpp>

namespace tsdf_esdf_ros
{

inline void validateSnapshotManifestContract(
  const tsdf_esdf_msgs::msg::SnapshotManifest & manifest, const std::string & reference_frame_id)
{
  if (
    manifest.schema_version != 1u || manifest.pool_uuid.empty() ||
    manifest.pool_uuid.size() > 128u || manifest.observations.empty() ||
    manifest.observations.size() > 4u ||
    manifest.observations.size() != manifest.calibrations.size()) {
    throw std::invalid_argument("snapshot manifest shape or schema is invalid");
  }
  const auto & p = manifest.provenance;
  if (
    p.provider_instance_id == 0u || p.rig_id.empty() || p.capture_sequence == 0u ||
    p.capture_sequence_epoch == 0u || p.tf_snapshot_sequence == 0u ||
    p.calibration_generation == 0u || p.time_domain.empty() ||
    timeToNanoseconds(p.capture_stamp) == 0u || timeToNanoseconds(p.first_source_stamp) == 0u ||
    timeToNanoseconds(p.last_source_stamp) == 0u ||
    timeToNanoseconds(p.first_source_stamp) > timeToNanoseconds(p.last_source_stamp)) {
    throw std::invalid_argument("snapshot manifest provenance is incomplete");
  }
  if (reference_frame_id.empty()) {
    throw std::invalid_argument("snapshot manifest reference frame is empty");
  }
  for (std::size_t index = 0u; index < manifest.observations.size(); ++index) {
    const auto & observation = manifest.observations[index];
    const auto & calibration = manifest.calibrations[index];
    if (
      observation.camera_id.empty() || observation.camera_id != calibration.camera_id ||
      observation.calibration_version == 0u ||
      observation.calibration_version != calibration.calibration_version ||
      calibration.depth_frame_id.empty() || observation.depth.source_frame_id.empty() ||
      observation.depth.source_sequence == 0u ||
      timeToNanoseconds(observation.depth.source_stamp) == 0u ||
      observation.depth_to_reference_transform.header.frame_id != reference_frame_id ||
      observation.depth_to_reference_transform.child_frame_id != calibration.depth_frame_id ||
      observation.depth_to_reference_transform.header.stamp.sec < 0 ||
      timeToNanoseconds(observation.depth_to_reference_transform.header.stamp) == 0u) {
      std::ostringstream error;
      error << "snapshot observation identity or transform is invalid at index " << index
            << " camera=" << observation.camera_id << " calibration=" << calibration.camera_id
            << " depth_frame=" << observation.depth.source_frame_id
            << " calibration_depth_frame=" << calibration.depth_frame_id
            << " tf_parent=" << observation.depth_to_reference_transform.header.frame_id
            << " expected_parent=" << reference_frame_id
            << " tf_child=" << observation.depth_to_reference_transform.child_frame_id;
      throw std::invalid_argument(error.str());
    }
  }
}

}  // namespace tsdf_esdf_ros

#endif
