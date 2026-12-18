// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cstdint>
#include <string>
#include <tsdf_esdf_msgs/msg/camera_calibration.hpp>
#include <tsdf_esdf_msgs/msg/snapshot_manifest.hpp>
#include <tsdf_esdf_ros/snapshot_manifest_contract.hpp>

namespace
{

tsdf_esdf_msgs::msg::SnapshotManifest makeManifest()
{
  tsdf_esdf_msgs::msg::SnapshotManifest manifest;
  manifest.schema_version = 1u;
  manifest.pool_uuid = "camera_rig_epoch_7";
  manifest.provenance.provider_instance_id = 3u;
  manifest.provenance.rig_id = "camera_rig";
  manifest.provenance.capture_sequence = 12u;
  manifest.provenance.capture_sequence_epoch = 7u;
  manifest.provenance.capture_stamp.sec = 10;
  manifest.provenance.first_source_stamp.sec = 10;
  manifest.provenance.last_source_stamp.sec = 10;
  manifest.provenance.tf_snapshot_sequence = 12u;
  manifest.provenance.calibration_generation = 4u;
  manifest.provenance.time_domain = "ROS_TIME";

  tsdf_esdf_msgs::msg::CameraCalibration calibration;
  calibration.camera_id = "front";
  calibration.depth_frame_id = "front_depth_optical_frame";
  calibration.width = 2u;
  calibration.height = 1u;
  calibration.calibration_version = 4u;
  calibration.intrinsic_matrix[0] = 1.0;
  calibration.intrinsic_matrix[2] = 1.0;
  calibration.intrinsic_matrix[4] = 1.0;
  calibration.intrinsic_matrix[5] = 1.0;
  calibration.intrinsic_matrix[8] = 1.0;
  manifest.calibrations.push_back(calibration);

  tsdf_esdf_msgs::msg::CameraObservation observation;
  observation.camera_id = "front";
  observation.calibration_version = 4u;
  observation.depth.source_frame_id = "front_depth_optical_frame";
  observation.depth.source_sequence = 99u;
  observation.depth.source_stamp.sec = 10;
  observation.depth_to_reference_transform.header.frame_id = "map";
  observation.depth_to_reference_transform.header.stamp.sec = 10;
  observation.depth_to_reference_transform.child_frame_id = "front_depth_optical_frame";
  manifest.observations.push_back(observation);
  return manifest;
}

}  // namespace

TEST(SnapshotManifestContract, AcceptsCompleteOwnedSnapshot)
{
  EXPECT_NO_THROW(tsdf_esdf_ros::validateSnapshotManifestContract(makeManifest(), "map"));
}

TEST(SnapshotManifestContract, RejectsCameraCalibrationIdentityMismatch)
{
  auto manifest = makeManifest();
  manifest.observations[0].camera_id = "rear";
  EXPECT_THROW(
    tsdf_esdf_ros::validateSnapshotManifestContract(manifest, "map"), std::invalid_argument);
}

TEST(SnapshotManifestContract, RejectsMissingOrWrongTransform)
{
  auto manifest = makeManifest();
  manifest.observations[0].depth_to_reference_transform.child_frame_id = "wrong";
  EXPECT_THROW(
    tsdf_esdf_ros::validateSnapshotManifestContract(manifest, "map"), std::invalid_argument);

  manifest = makeManifest();
  manifest.observations[0].depth_to_reference_transform.header.stamp.sec = 0;
  manifest.observations[0].depth_to_reference_transform.header.stamp.nanosec = 0u;
  EXPECT_THROW(
    tsdf_esdf_ros::validateSnapshotManifestContract(manifest, "map"), std::invalid_argument);
}

TEST(SnapshotManifestContract, RejectsIncompleteEpochAndSequenceProvenance)
{
  auto manifest = makeManifest();
  manifest.provenance.capture_sequence_epoch = 0u;
  EXPECT_THROW(
    tsdf_esdf_ros::validateSnapshotManifestContract(manifest, "map"), std::invalid_argument);

  manifest = makeManifest();
  manifest.observations[0].depth.source_sequence = 0u;
  EXPECT_THROW(
    tsdf_esdf_ros::validateSnapshotManifestContract(manifest, "map"), std::invalid_argument);
}
