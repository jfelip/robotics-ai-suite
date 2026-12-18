// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tsdf_esdf_ros/ros_message_mapping.hpp>

namespace
{

sensor_msgs::msg::Image image()
{
  sensor_msgs::msg::Image value;
  value.header.frame_id = "front_yn_depth_optical_frame";
  value.header.stamp.sec = 12;
  value.header.stamp.nanosec = 34u;
  value.encoding = "16UC1";
  value.width = 2u;
  value.height = 2u;
  value.step = 6u;
  value.is_bigendian = 0u;
  value.data = {1u, 2u, 3u, 4u, 5u, 6u, 7u, 8u, 9u, 10u, 11u, 12u};
  return value;
}

sensor_msgs::msg::CameraInfo cameraInfo()
{
  sensor_msgs::msg::CameraInfo value;
  value.header.frame_id = "front_yn_depth_optical_frame";
  value.width = 2u;
  value.height = 2u;
  value.k[0] = 100.0;
  value.k[2] = 1.0;
  value.k[4] = 101.0;
  value.k[5] = 1.5;
  value.d = {0.0, 0.0, 0.0, 0.0, 0.0};
  return value;
}

}  // namespace

TEST(RosMessageMapping, CopiesImageMetadataAndPayload)
{
  const auto payload = tsdf_esdf_ros::mapRosDepthImage(image(), "front_yn", 7u);
  EXPECT_EQ(payload.encoding, "16UC1");
  EXPECT_EQ(payload.width, 2u);
  EXPECT_EQ(payload.height, 2u);
  EXPECT_EQ(payload.step, 6u);
  EXPECT_FALSE(payload.is_bigendian);
  EXPECT_EQ(payload.source_stamp.sec, 12);
  EXPECT_EQ(payload.source_stamp.nanosec, 34u);
  EXPECT_EQ(payload.source_sequence, 7u);
  EXPECT_EQ(payload.source_frame_id, "front_yn_depth_optical_frame");
  ASSERT_EQ(payload.data.size(), 12u);
  EXPECT_EQ(payload.data[5], 6u);
}

TEST(RosMessageMapping, CopiesCameraInfoAndAssignsLogicalIdentity)
{
  const auto calibration = tsdf_esdf_ros::mapRosCameraInfo(
    cameraInfo(), "front_yn", 3u, "front_yn_color_optical_frame", false);
  EXPECT_EQ(calibration.camera_id, "front_yn");
  EXPECT_EQ(calibration.depth_frame_id, "front_yn_depth_optical_frame");
  EXPECT_EQ(calibration.color_frame_id, "front_yn_color_optical_frame");
  EXPECT_EQ(calibration.width, 2u);
  EXPECT_EQ(calibration.height, 2u);
  EXPECT_EQ(calibration.intrinsic_matrix[0], 100.0);
  EXPECT_EQ(calibration.intrinsic_matrix[4], 101.0);
  EXPECT_EQ(calibration.calibration_version, 3u);
  EXPECT_EQ(calibration.distortion_coefficients.size(), 5u);
}

TEST(RosMessageMapping, RejectsMalformedImageAndCalibration)
{
  auto bad_image = image();
  bad_image.encoding = "32FC1";
  EXPECT_THROW(tsdf_esdf_ros::mapRosDepthImage(bad_image, "front_yn", 7u), std::invalid_argument);

  auto bad_info = cameraInfo();
  bad_info.k[0] = 0.0;
  EXPECT_THROW(tsdf_esdf_ros::mapRosCameraInfo(bad_info, "front_yn", 3u), std::invalid_argument);
}
