// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cstdint>
#include <string>
#include <tsdf_esdf_msgs/msg/camera_calibration.hpp>
#include <tsdf_esdf_msgs/msg/image_payload.hpp>
#include <tsdf_esdf_ros/live_capture_acceptance.hpp>
#include <vector>

namespace
{

tsdf_esdf_msgs::msg::CameraCalibration calibration(const std::string & id)
{
  tsdf_esdf_msgs::msg::CameraCalibration c;
  c.camera_id = id;
  c.depth_frame_id = id + "_optical";
  c.width = 2u;
  c.height = 1u;
  c.calibration_version = 3u;
  c.intrinsic_matrix[0] = 1.0;
  c.intrinsic_matrix[2] = 1.0;
  c.intrinsic_matrix[4] = 1.0;
  c.intrinsic_matrix[5] = 1.0;
  c.intrinsic_matrix[8] = 1.0;
  return c;
}

tsdf_esdf_msgs::msg::ImagePayload image(
  const std::string & id, std::uint64_t sequence, std::uint32_t nanosec)
{
  tsdf_esdf_msgs::msg::ImagePayload p;
  p.encoding = "16UC1";
  p.width = 2u;
  p.height = 1u;
  p.step = 4u;
  p.source_frame_id = id;
  p.source_sequence = sequence;
  p.source_stamp.sec = 10;
  p.source_stamp.nanosec = nanosec;
  p.data.push_back(1000u);
  p.data.push_back(0u);
  p.data.push_back(1000u);
  p.data.push_back(0u);
  return p;
}

}  // namespace

TEST(LiveCaptureAcceptance, AcceptsFourCameraOwnedCopyCohort)
{
  const std::vector<std::string> ids = {"cam0", "cam1", "cam2", "cam3"};
  tsdf_esdf_ros::FourCameraCaptureAcceptance acceptance(ids, 100u);
  for (std::size_t i = 0u; i < ids.size(); ++i) acceptance.setCalibration(calibration(ids[i]));
  std::vector<tsdf_esdf_msgs::msg::ImagePayload> images;
  for (std::size_t i = 0u; i < ids.size(); ++i)
    images.push_back(image(ids[i], 4u, static_cast<std::uint32_t>(i * 10u)));
  std::uint64_t sequence = 0u;
  EXPECT_TRUE(acceptance.accept(images, acceptance.epoch().provider_epoch, &sequence))
    << acceptance.lastRejection();
  EXPECT_EQ(sequence, 4u);
  EXPECT_EQ(acceptance.acceptedCount(), 1u);
}

TEST(LiveCaptureAcceptance, RejectsFaultsAndOldEpochAfterReconnect)
{
  const std::vector<std::string> ids = {"cam0", "cam1", "cam2", "cam3"};
  tsdf_esdf_ros::FourCameraCaptureAcceptance acceptance(ids, 100u);
  for (std::size_t i = 0u; i < ids.size(); ++i) acceptance.setCalibration(calibration(ids[i]));
  const std::uint64_t old_epoch = acceptance.epoch().provider_epoch;
  std::vector<tsdf_esdf_msgs::msg::ImagePayload> images;
  for (std::size_t i = 0u; i < ids.size(); ++i)
    images.push_back(image(ids[i], 1u, static_cast<std::uint32_t>(i * 10u)));
  images[3].source_stamp.nanosec = 1000u;
  EXPECT_FALSE(acceptance.accept(images, old_epoch, 0));
  acceptance.reconnect();
  EXPECT_FALSE(acceptance.accept(images, old_epoch, 0));
  EXPECT_TRUE(acceptance.acceptedCount() == 0u);
  EXPECT_GE(acceptance.rejectedCount(), 2u);
}
