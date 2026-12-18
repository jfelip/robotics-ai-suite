// SPDX-FileCopyrightText: 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <algorithm>
#include <set>
#include <stdexcept>
#include <string>
#include <tsdf_esdf_ros/field_instance_id.hpp>

TEST(FieldInstanceId, PreservesLabelAndAddsHexIncarnation)
{
  const std::string label = "filtered_camera_field";
  const auto id = tsdf_esdf_ros::make_field_instance_id(label);
  EXPECT_EQ(id.substr(0u, label.size() + 1u), label + "-");
  const auto suffix = id.substr(label.size() + 1u);
  EXPECT_EQ(suffix.size(), 32u);
  EXPECT_TRUE(std::all_of(suffix.begin(), suffix.end(), [](char value) {
    return (value >= '0' && value <= '9') || (value >= 'a' && value <= 'f');
  }));
}

TEST(FieldInstanceId, PreservesEveryValidLabelWithinWireBound)
{
  for (std::size_t length = 1u; length <= 31u; ++length) {
    const std::string label(length, 'x');
    const auto id = tsdf_esdf_ros::make_field_instance_id(label);
    EXPECT_EQ(id.substr(0u, length), label);
    EXPECT_EQ(id.size(), length + 33u);
    EXPECT_LE(id.size(), 64u);
  }
  EXPECT_EQ(tsdf_esdf_ros::make_field_instance_id(std::string(31u, 'x')).size(), 64u);
}

TEST(FieldInstanceId, RejectsEmptyAndOverlongLabelsWithoutTruncation)
{
  EXPECT_THROW(tsdf_esdf_ros::make_field_instance_id(""), std::invalid_argument);
  EXPECT_THROW(tsdf_esdf_ros::make_field_instance_id(std::string(32u, 'x')), std::invalid_argument);
  EXPECT_THROW(tsdf_esdf_ros::make_field_instance_id(std::string(64u, 'x')), std::invalid_argument);
  EXPECT_THROW(tsdf_esdf_ros::make_field_instance_id(std::string(65u, 'x')), std::invalid_argument);
}

TEST(FieldInstanceId, ConsecutiveStartsWithSameLabelHaveDistinctIncarnations)
{
  std::set<std::string> ids;
  for (std::size_t start = 0u; start < 256u; ++start) {
    const auto id = tsdf_esdf_ros::make_field_instance_id("filtered_camera_field");
    EXPECT_TRUE(ids.insert(id).second);
  }
}
