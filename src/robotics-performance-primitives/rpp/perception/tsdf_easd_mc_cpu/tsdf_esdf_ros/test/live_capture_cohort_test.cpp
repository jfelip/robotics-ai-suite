// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <string>
#include <tsdf_esdf_ros/live_capture_cohort.hpp>
#include <vector>

namespace
{

const std::vector<std::string> kCameras = {"front_yn", "front_yp", "back_yn", "back_yp"};

tsdf_esdf_msgs::msg::CameraCalibration calibration(const std::string & id)
{
  tsdf_esdf_msgs::msg::CameraCalibration value;
  value.camera_id = id;
  value.depth_frame_id = id + "_depth_optical_frame";
  value.width = 2u;
  value.height = 1u;
  value.intrinsic_matrix[0] = 100.0;
  value.intrinsic_matrix[2] = 1.0;
  value.intrinsic_matrix[4] = 100.0;
  value.intrinsic_matrix[5] = 1.0;
  value.calibration_version = 1u;
  return value;
}

tsdf_esdf_msgs::msg::ImagePayload image(
  const std::string & id, std::uint64_t sequence, std::uint32_t nanosec)
{
  tsdf_esdf_msgs::msg::ImagePayload value;
  value.encoding = "16UC1";
  value.width = 2u;
  value.height = 1u;
  value.step = 4u;
  value.data = {1u, 0u, 2u, 0u};
  value.source_stamp.sec = 10;
  value.source_stamp.nanosec = nanosec;
  value.source_sequence = sequence;
  value.source_frame_id = id + "_depth_optical_frame";
  return value;
}

void configure(tsdf_esdf_ros::FourCameraLiveCohort * cohort)
{
  for (const auto & id : kCameras) {
    cohort->setCalibration(calibration(id));
  }
}

}  // namespace

TEST(LiveCaptureCohort, EmitsOneOrderedCaptureAfterAllCamerasArrive)
{
  tsdf_esdf_ros::FourCameraLiveCohort cohort(kCameras, 100u);
  configure(&cohort);
  tsdf_esdf_ros::AcceptedCapture accepted;

  EXPECT_FALSE(cohort.submit("back_yp", image("back_yp", 4u, 80u), 1u, 4u, &accepted));
  EXPECT_FALSE(cohort.submit("front_yn", image("front_yn", 4u, 0u), 1u, 4u, &accepted));
  EXPECT_FALSE(cohort.submit("back_yn", image("back_yn", 4u, 40u), 1u, 4u, &accepted));
  EXPECT_TRUE(cohort.submit("front_yp", image("front_yp", 4u, 60u), 1u, 4u, &accepted));

  ASSERT_EQ(accepted.images.size(), kCameras.size());
  for (std::size_t i = 0u; i < kCameras.size(); ++i) {
    EXPECT_EQ(accepted.images[i].camera_id, kCameras[i]);
    EXPECT_EQ(accepted.images[i].image.source_frame_id, kCameras[i] + "_depth_optical_frame");
    EXPECT_EQ(accepted.calibrations[i].camera_id, kCameras[i]);
    EXPECT_EQ(accepted.calibrations[i].calibration_version, 1u);
  }
  EXPECT_EQ(accepted.measured_skew_nanoseconds, 80u);
  auto updated = calibration(kCameras.front());
  updated.calibration_version = 9u;
  cohort.setCalibration(updated);
  EXPECT_EQ(accepted.calibrations.front().calibration_version, 1u);
}

TEST(LiveCaptureCohort, RejectsIncompleteAndMixedSequences)
{
  tsdf_esdf_ros::FourCameraLiveCohort cohort(kCameras, 100u);
  configure(&cohort);

  EXPECT_FALSE(cohort.submit("front_yn", image("front_yn", 5u, 0u), 1u, 5u, nullptr));
  EXPECT_FALSE(cohort.submit("front_yp", image("front_yp", 6u, 10u), 1u, 6u, nullptr));
  EXPECT_FALSE(cohort.submit("unknown", image("unknown", 6u, 20u), 1u, 6u, nullptr));
}

TEST(LiveCaptureCohort, ReconnectDropsPendingOldEpoch)
{
  tsdf_esdf_ros::FourCameraLiveCohort cohort(kCameras, 100u);
  configure(&cohort);
  EXPECT_FALSE(cohort.submit("front_yn", image("front_yn", 7u, 0u), 1u, 7u, nullptr));
  cohort.reconnect();

  EXPECT_FALSE(cohort.submit("front_yp", image("front_yp", 7u, 10u), 1u, 7u, nullptr));
  EXPECT_FALSE(cohort.submit("front_yn", image("front_yn", 1u, 0u), 2u, 1u, nullptr));
}
