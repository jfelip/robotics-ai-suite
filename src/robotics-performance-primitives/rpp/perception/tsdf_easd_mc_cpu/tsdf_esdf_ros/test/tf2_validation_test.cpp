// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tsdf_esdf_ros/tf2_validation.hpp>

TEST(Tf2Validation, AcceptsFreshTransformWithExpectedDirection)
{
  geometry_msgs::msg::TransformStamped message;
  message.header.frame_id = "panda_umi_panda_base_link";
  message.header.stamp.sec = 10;
  message.header.stamp.nanosec = 100u;
  message.child_frame_id = "front_yn_depth_optical_frame";
  message.transform.rotation.w = 1.0;
  message.transform.translation.x = 0.25;

  builtin_interfaces::msg::Time query;
  query.sec = 10;
  query.nanosec = 200u;
  const auto sample = tsdf_esdf_ros::mapTf2Transform(
    message, "panda_umi_panda_base_link", "front_yn_depth_optical_frame", query, 1000u, 4u);
  EXPECT_EQ(sample.sequence, 4u);
  EXPECT_FLOAT_EQ(sample.transform.isometry().translation().x(), 0.25f);
}

TEST(Tf2Validation, RejectsWrongDirectionAndStaleTransform)
{
  geometry_msgs::msg::TransformStamped message;
  message.header.frame_id = "front_yn_depth_optical_frame";
  message.header.stamp.sec = 9;
  message.child_frame_id = "panda_umi_panda_base_link";
  message.transform.rotation.w = 1.0;
  builtin_interfaces::msg::Time query;
  query.sec = 10;

  EXPECT_THROW(
    tsdf_esdf_ros::mapTf2Transform(
      message, "panda_umi_panda_base_link", "front_yn_depth_optical_frame", query, 100u, 1u),
    std::invalid_argument);
}
