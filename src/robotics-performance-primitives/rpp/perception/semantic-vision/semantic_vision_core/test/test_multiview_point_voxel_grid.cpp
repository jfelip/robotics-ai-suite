// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <algorithm>
#include <limits>
#include <vector>

#include "semantic_vision_core/multiview_point_voxel_grid.h"

namespace semantic_vision
{
namespace
{

VoxelPointInput point(
  double x, double y, double z, const std::string & camera_id, std::size_t member_index)
{
  VoxelPointInput input;
  input.position = cv::Vec3d(x, y, z);
  input.camera_id = camera_id;
  input.member_index = member_index;
  return input;
}

void expect_same_grid(
  const std::vector<OccupiedVoxel3d> & first, const std::vector<OccupiedVoxel3d> & second)
{
  ASSERT_EQ(first.size(), second.size());
  for (std::size_t index = 0U; index < first.size(); ++index) {
    EXPECT_TRUE(first[index].key == second[index].key);
    EXPECT_EQ(first[index].center, second[index].center);
    EXPECT_EQ(first[index].source_count, second[index].source_count);
    EXPECT_EQ(first[index].camera_ids, second[index].camera_ids);
    ASSERT_EQ(
      first[index].camera_representatives.size(), second[index].camera_representatives.size());
    for (std::size_t camera = 0U; camera < first[index].camera_representatives.size(); ++camera) {
      const VoxelPointInput & first_point = first[index].camera_representatives[camera];
      const VoxelPointInput & second_point = second[index].camera_representatives[camera];
      EXPECT_EQ(first_point.position, second_point.position);
      EXPECT_EQ(first_point.camera_id, second_point.camera_id);
      EXPECT_EQ(first_point.member_index, second_point.member_index);
    }
  }
}

TEST(MultiviewPointVoxelGrid, QuantizesPositiveBoundaries)
{
  const std::vector<VoxelPointInput> inputs{
    point(0.0, 0.009, 0.01, "camera", 0U), point(0.009999, 0.01, 0.019999, "camera", 1U),
    point(0.01, 0.02, 0.02, "camera", 2U), point(0.03, 0.03, 0.03, "camera", 3U)};
  std::vector<OccupiedVoxel3d> output;

  const Status status = build_point_voxel_grid(inputs, 0.01, output);

  ASSERT_TRUE(status.is_ok());
  ASSERT_EQ(output.size(), 4U);
  EXPECT_TRUE((output[0].key == VoxelKey3d{0, 0, 1}));
  EXPECT_TRUE((output[1].key == VoxelKey3d{0, 1, 1}));
  EXPECT_TRUE((output[2].key == VoxelKey3d{1, 2, 2}));
  EXPECT_TRUE((output[3].key == VoxelKey3d{3, 3, 3}));
  EXPECT_EQ(output[0].center, cv::Vec3d(0.005, 0.005, 0.015));
}

TEST(MultiviewPointVoxelGrid, UsesFloorForNegativeCoordinates)
{
  const std::vector<VoxelPointInput> inputs{
    point(-0.010001, 0.0, 0.0, "camera", 0U), point(-0.01, 0.0, 0.0, "camera", 1U),
    point(-0.000001, 0.0, 0.0, "camera", 2U)};
  std::vector<OccupiedVoxel3d> output;

  ASSERT_TRUE(build_point_voxel_grid(inputs, 0.01, output).is_ok());

  ASSERT_EQ(output.size(), 2U);
  EXPECT_TRUE((output[0].key == VoxelKey3d{-2, 0, 0}));
  EXPECT_TRUE((output[1].key == VoxelKey3d{-1, 0, 0}));
  EXPECT_EQ(output[1].source_count, 2U);
  EXPECT_EQ(output[1].center, cv::Vec3d(-0.005, 0.005, 0.005));
}

TEST(MultiviewPointVoxelGrid, IsIndependentOfInputOrder)
{
  std::vector<VoxelPointInput> inputs{
    point(0.004, 0.004, 0.004, "back", 9U), point(-0.002, 0.004, 0.004, "front", 3U),
    point(0.016, 0.004, 0.004, "front", 4U), point(0.008, 0.004, 0.004, "back", 2U)};
  std::vector<OccupiedVoxel3d> forward;
  std::vector<OccupiedVoxel3d> reversed;

  ASSERT_TRUE(build_point_voxel_grid(inputs, forward).is_ok());
  std::reverse(inputs.begin(), inputs.end());
  ASSERT_TRUE(build_point_voxel_grid(inputs, reversed).is_ok());

  expect_same_grid(forward, reversed);
}

TEST(MultiviewPointVoxelGrid, PreservesCameraProvenanceAndSelectsMedoids)
{
  const std::vector<VoxelPointInput> inputs{
    point(0.09375, 0.0625, 0.0625, "camera_a", 8U), point(0.03125, 0.0625, 0.0625, "camera_a", 7U),
    point(0.03125, 0.0625, 0.0625, "camera_a", 2U), point(0.05, 0.0625, 0.0625, "camera_b", 6U)};
  std::vector<OccupiedVoxel3d> output;

  ASSERT_TRUE(build_point_voxel_grid(inputs, 0.125, output).is_ok());

  ASSERT_EQ(output.size(), 1U);
  EXPECT_EQ(output[0].source_count, 4U);
  EXPECT_EQ(output[0].camera_ids, (std::vector<std::string>{"camera_a", "camera_b"}));
  ASSERT_EQ(output[0].camera_representatives.size(), 2U);
  EXPECT_EQ(output[0].camera_representatives[0].position, cv::Vec3d(0.03125, 0.0625, 0.0625));
  EXPECT_EQ(output[0].camera_representatives[0].member_index, 2U);
  EXPECT_EQ(output[0].camera_representatives[1].position, cv::Vec3d(0.05, 0.0625, 0.0625));
  EXPECT_EQ(output[0].camera_representatives[1].member_index, 6U);
}

TEST(MultiviewPointVoxelGrid, RejectsInvalidInputs)
{
  std::vector<OccupiedVoxel3d> output;
  const std::vector<VoxelPointInput> valid{point(0.0, 0.0, 0.0, "camera", 0U)};

  EXPECT_EQ(build_point_voxel_grid(valid, 0.0, output).code(), StatusCode::kInvalidArgument);
  EXPECT_EQ(
    build_point_voxel_grid(valid, std::numeric_limits<double>::infinity(), output).code(),
    StatusCode::kInvalidArgument);
  EXPECT_EQ(
    build_point_voxel_grid(
      {point(std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0, "camera", 0U)}, 0.01, output)
      .code(),
    StatusCode::kInvalidArgument);
  EXPECT_EQ(
    build_point_voxel_grid({point(0.0, 0.0, 0.0, "", 0U)}, 0.01, output).code(),
    StatusCode::kInvalidArgument);
  EXPECT_EQ(
    build_point_voxel_grid(
      {point(1.0, 0.0, 0.0, "camera", 0U)}, std::numeric_limits<double>::denorm_min(), output)
      .code(),
    StatusCode::kInvalidArgument);
  EXPECT_TRUE(output.empty());
}

}  // namespace
}  // namespace semantic_vision
