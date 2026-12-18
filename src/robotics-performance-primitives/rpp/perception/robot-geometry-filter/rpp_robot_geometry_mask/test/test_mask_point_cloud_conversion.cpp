// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cstddef>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <stdexcept>
#include <vector>

#include "rpp_robot_geometry_mask/mask_point_cloud_conversion.hpp"

namespace rpp_robot_geometry_mask
{
namespace
{

robot_geometry_mask_msgs::msg::DenseRobotMask make_mask()
{
  robot_geometry_mask_msgs::msg::DenseRobotMask mask;
  mask.header.frame_id = "workcell_volume";
  mask.header.stamp.sec = 42;
  mask.header.stamp.nanosec = 7U;
  mask.sequence = 11U;
  mask.size_x = 3U;
  mask.size_y = 2U;
  mask.size_z = 2U;
  mask.origin.x = -1.0;
  mask.origin.y = 2.0;
  mask.origin.z = 0.25;
  mask.voxel_size = 0.5F;
  mask.padding = 0.5F;
  mask.encoding = robot_geometry_mask_msgs::msg::DenseRobotMask::ENCODING_BITPACKED_LSB0;
  mask.data = {0U, 0U};
  return mask;
}

void set_bit(robot_geometry_mask_msgs::msg::DenseRobotMask & mask, const std::size_t index)
{
  mask.data[index >> 3] |= static_cast<uint8_t>(1U << (index & 7U));
}

std::vector<float> field_values(
  const sensor_msgs::msg::PointCloud2 & cloud, const std::string & field)
{
  std::vector<float> values;
  values.reserve(cloud.width);
  for (sensor_msgs::PointCloud2ConstIterator<float> iterator(cloud, field);
       iterator != iterator.end(); ++iterator) {
    values.push_back(*iterator);
  }
  return values;
}

TEST(MaskPointCloudConversion, DecodesLsbBitsAndXFastestIndices)
{
  auto mask = make_mask();
  set_bit(mask, 0U);
  set_bit(mask, 5U);
  set_bit(mask, 6U);
  set_bit(mask, 11U);

  const auto validation = validate_mask(mask);
  ASSERT_TRUE(validation.valid) << validation.error;
  EXPECT_EQ(validation.voxel_count, 12U);
  EXPECT_EQ(validation.occupied_count, 4U);

  const auto cloud = mask_to_point_cloud(mask);
  EXPECT_EQ(cloud.header.frame_id, mask.header.frame_id);
  EXPECT_EQ(cloud.header.stamp, mask.header.stamp);
  EXPECT_EQ(cloud.width, 4U);
  EXPECT_EQ(cloud.height, 1U);

  EXPECT_EQ(field_values(cloud, "x"), (std::vector<float>{-0.75F, 0.25F, -0.75F, 0.25F}));
  EXPECT_EQ(field_values(cloud, "y"), (std::vector<float>{2.25F, 2.75F, 2.25F, 2.75F}));
  EXPECT_EQ(field_values(cloud, "z"), (std::vector<float>{0.5F, 0.5F, 1.0F, 1.0F}));
}

TEST(MaskPointCloudConversion, DeterministicallyDecimatesOccupiedVoxels)
{
  auto mask = make_mask();
  set_bit(mask, 0U);
  set_bit(mask, 5U);
  set_bit(mask, 6U);
  set_bit(mask, 11U);

  const auto cloud = mask_to_point_cloud(mask, 2U);
  EXPECT_EQ(cloud.width, 2U);
  EXPECT_EQ(field_values(cloud, "x"), (std::vector<float>{-0.75F, -0.75F}));
  EXPECT_EQ(field_values(cloud, "z"), (std::vector<float>{0.5F, 1.0F}));
}

TEST(MaskPointCloudConversion, RejectsPayloadSizeMismatch)
{
  auto mask = make_mask();
  mask.data.pop_back();

  const auto validation = validate_mask(mask);
  EXPECT_FALSE(validation.valid);
  EXPECT_THROW(mask_to_point_cloud(mask), std::invalid_argument);
}

TEST(MaskPointCloudConversion, CreatesBoundsLineMarker)
{
  const auto mask = make_mask();
  const auto marker = mask_to_bounds_marker(mask);

  EXPECT_EQ(marker.header, mask.header);
  EXPECT_EQ(marker.type, visualization_msgs::msg::Marker::LINE_LIST);
  EXPECT_EQ(marker.action, visualization_msgs::msg::Marker::ADD);
  EXPECT_FLOAT_EQ(marker.color.a, 0.2F);
  EXPECT_FLOAT_EQ(marker.scale.x, mask.voxel_size);
  ASSERT_EQ(marker.points.size(), 24U);

  const double maximum_x = mask.origin.x + mask.size_x * mask.voxel_size;
  const double maximum_y = mask.origin.y + mask.size_y * mask.voxel_size;
  const double maximum_z = mask.origin.z + mask.size_z * mask.voxel_size;
  for (const auto & point : marker.points) {
    EXPECT_TRUE(point.x == mask.origin.x || point.x == maximum_x);
    EXPECT_TRUE(point.y == mask.origin.y || point.y == maximum_y);
    EXPECT_TRUE(point.z == mask.origin.z || point.z == maximum_z);
  }
}

}  // namespace
}  // namespace rpp_robot_geometry_mask