// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <Eigen/Geometry>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <tsdf_esdf_ros/input_mapping.hpp>
#include <vector>

namespace
{

tsdf_esdf_msgs::msg::ImagePayload makeDepth(bool bigendian)
{
  tsdf_esdf_msgs::msg::ImagePayload image;
  image.encoding = "16UC1";
  image.width = 2u;
  image.height = 2u;
  image.step = 6u;
  image.is_bigendian = bigendian;
  image.source_frame_id = "camera_depth";
  image.source_sequence = 11u;
  image.source_stamp.sec = 3;
  image.source_stamp.nanosec = 4u;
  image.data.resize(12u, 0u);
  const std::uint16_t values[] = {1000u, 2000u, 0u, 4000u};
  for (std::size_t index = 0u; index < 4u; ++index) {
    const std::size_t offset = (index / 2u) * 6u + (index % 2u) * 2u;
    if (bigendian) {
      image.data[offset] = static_cast<std::uint8_t>(values[index] >> 8u);
      image.data[offset + 1u] = static_cast<std::uint8_t>(values[index]);
    } else {
      image.data[offset] = static_cast<std::uint8_t>(values[index]);
      image.data[offset + 1u] = static_cast<std::uint8_t>(values[index] >> 8u);
    }
  }
  return image;
}

}  // namespace

TEST(InputMapping, ConvertsLittleAndBigEndianDepthWithStride)
{
  const tsdf_esdf::DepthImage little = tsdf_esdf_ros::mapDepthImage(makeDepth(false), 0.001f);
  const tsdf_esdf::DepthImage big = tsdf_esdf_ros::mapDepthImage(makeDepth(true), 0.001f);
  EXPECT_EQ(little.rowStridePixels(), 3u);
  EXPECT_FLOAT_EQ(little.depthMeters(0, 0), 1.0f);
  EXPECT_FLOAT_EQ(big.depthMeters(1, 1), 4.0f);
  EXPECT_FALSE(little.valid(0, 1));
  EXPECT_EQ(little.sequence(), 11u);
  EXPECT_EQ(little.timestampNanoseconds(), 3000000004ull);
}

TEST(InputMapping, ReadOnlyViewMatchesOwnedImageWithoutCopying)
{
  const tsdf_esdf_msgs::msg::ImagePayload little_message = makeDepth(false);
  const tsdf_esdf::DepthImage owned = tsdf_esdf_ros::mapDepthImage(little_message, 0.001f);
  const tsdf_esdf::ConstDepthImageView view =
    tsdf_esdf_ros::mapDepthImageView(little_message, 0.001f);
  EXPECT_EQ(view.rowStridePixels(), owned.rowStridePixels());
  EXPECT_EQ(view.atOffset(0u), owned.at(0, 0));
  EXPECT_EQ(view.atOffset(1u), owned.at(1, 0));
  EXPECT_EQ(view.atOffset(3u), owned.at(0, 1));
  EXPECT_EQ(view.atOffset(4u), owned.at(1, 1));
  EXPECT_EQ(view.atOffset(3u), 0u);
}

TEST(InputMapping, RejectsMalformedDepthMetadata)
{
  tsdf_esdf_msgs::msg::ImagePayload image = makeDepth(false);
  image.encoding = "32FC1";
  EXPECT_THROW(tsdf_esdf_ros::mapDepthImage(image, 0.001f), std::invalid_argument);
  image = makeDepth(false);
  image.step = 3u;
  EXPECT_THROW(tsdf_esdf_ros::mapDepthImage(image, 0.001f), std::invalid_argument);
  image = makeDepth(false);
  image.data.resize(2u);
  EXPECT_THROW(tsdf_esdf_ros::mapDepthImage(image, 0.001f), std::invalid_argument);
  image = makeDepth(false);
  image.source_sequence = 0u;
  EXPECT_THROW(tsdf_esdf_ros::mapDepthImage(image, 0.001f), std::invalid_argument);
}

TEST(InputMapping, ConvertsPinholeCalibrationAndRejectsDistortion)
{
  tsdf_esdf_msgs::msg::CameraCalibration calibration;
  calibration.camera_id = "camera_0";
  calibration.depth_frame_id = "camera_depth";
  calibration.color_frame_id = "base";
  calibration.width = 640u;
  calibration.height = 480u;
  calibration.intrinsic_matrix[0] = 500.0;
  calibration.intrinsic_matrix[2] = 320.0;
  calibration.intrinsic_matrix[4] = 501.0;
  calibration.intrinsic_matrix[5] = 240.0;
  calibration.intrinsic_matrix[8] = 1.0;
  calibration.calibration_version = 2u;
  const tsdf_esdf::CameraModel camera =
    tsdf_esdf_ros::mapCameraCalibration(calibration, tsdf_esdf::Transform::identity());
  EXPECT_EQ(camera.width(), 640);
  EXPECT_FLOAT_EQ(camera.fx(), 500.0f);
  EXPECT_EQ(camera.opticalFrameId(), "camera_depth");
  EXPECT_EQ(camera.baseFrameId(), "base");

  calibration.distortion_coefficients.push_back(0.01);
  EXPECT_THROW(
    tsdf_esdf_ros::mapCameraCalibration(calibration, tsdf_esdf::Transform::identity()),
    std::invalid_argument);
}

TEST(InputMapping, RejectsWrongOrStaleTransformSamples)
{
  tsdf_esdf_ros::TransformSample sample;
  sample.parent_frame_id = "map";
  sample.child_frame_id = "camera_depth";
  sample.sequence = 4u;
  sample.stamp.sec = 10;
  builtin_interfaces::msg::Time query;
  query.sec = 10;
  EXPECT_NO_THROW(
    tsdf_esdf_ros::validateTransformSample(sample, "map", "camera_depth", query, 100u));
  EXPECT_THROW(
    tsdf_esdf_ros::validateTransformSample(sample, "camera_depth", "map", query, 100u),
    std::invalid_argument);
  query.sec = 11;
  EXPECT_THROW(
    tsdf_esdf_ros::validateTransformSample(sample, "map", "camera_depth", query, 100u),
    std::invalid_argument);
}

TEST(InputMapping, GroupsCamerasBySequenceAndTimestampSkew)
{
  tsdf_esdf_msgs::msg::ImagePayload first = makeDepth(false);
  tsdf_esdf_msgs::msg::ImagePayload second = makeDepth(false);
  first.source_frame_id = "camera_0";
  second.source_frame_id = "camera_1";
  second.source_stamp.nanosec = 100u;
  std::vector<tsdf_esdf_msgs::msg::ImagePayload> images{first, second};
  const std::vector<std::string> camera_ids{"camera_0", "camera_1"};
  EXPECT_EQ(tsdf_esdf_ros::validateCaptureGroup(images, camera_ids, 96u), 11u);
  EXPECT_THROW(tsdf_esdf_ros::validateCaptureGroup(images, camera_ids, 95u), std::invalid_argument);
  second.source_sequence = 12u;
  images[1] = second;
  EXPECT_THROW(tsdf_esdf_ros::validateCaptureGroup(images, camera_ids, 96u), std::invalid_argument);
}
