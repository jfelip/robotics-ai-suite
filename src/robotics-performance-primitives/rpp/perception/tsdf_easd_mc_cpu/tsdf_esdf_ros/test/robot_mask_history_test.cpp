// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cstdint>
#include <memory>
#include <robot_geometry_mask_msgs/msg/dense_robot_mask.hpp>
#include <tsdf_esdf_ros/robot_mask_history.hpp>

namespace
{

robot_geometry_mask_msgs::msg::DenseRobotMask::ConstSharedPtr makeMask(
  std::uint64_t stamp_ns, std::uint64_t sequence)
{
  auto msg = std::make_shared<robot_geometry_mask_msgs::msg::DenseRobotMask>();
  msg->header.stamp.sec = static_cast<std::int32_t>(stamp_ns / 1000000000ull);
  msg->header.stamp.nanosec = static_cast<std::uint32_t>(stamp_ns % 1000000000ull);
  msg->sequence = sequence;
  return msg;
}

TEST(RobotMaskHistoryTest, SelectsNearestMaskToHistoricalCaptureStamp)
{
  tsdf_esdf_ros::RobotMaskHistory history(1000000000ull, 64u);
  const std::uint64_t base = 10000000000ull;
  for (std::uint64_t i = 0u; i < 10u; ++i) {
    ASSERT_TRUE(history.insert(makeMask(base + i * 20000000ull, i + 1u)));
  }

  tsdf_esdf_ros::RobotMaskLookupResult lookup;
  // Query 120 ms behind latest: exact hit on entry 3 (base + 60 ms).
  ASSERT_TRUE(history.findNearest(base + 60000000ull, &lookup));
  EXPECT_EQ(lookup.mask->sequence, 4u);
  EXPECT_EQ(lookup.abs_skew_nanoseconds, 0u);
  EXPECT_EQ(lookup.signed_skew_nanoseconds, 0);
  EXPECT_EQ(lookup.latest_stamp_nanoseconds, base + 180000000ull);

  // Query slightly after entry 3 (base + 64 ms) selects entry 3 (-4 ms skew).
  ASSERT_TRUE(history.findNearest(base + 64000000ull, &lookup));
  EXPECT_EQ(lookup.mask->sequence, 4u);
  EXPECT_EQ(lookup.abs_skew_nanoseconds, 4000000ull);
  EXPECT_EQ(lookup.signed_skew_nanoseconds, -4000000ll);

  // Query closer to entry 4 (base + 76 ms) selects entry 4 (+4 ms skew).
  ASSERT_TRUE(history.findNearest(base + 76000000ull, &lookup));
  EXPECT_EQ(lookup.mask->sequence, 5u);
  EXPECT_EQ(lookup.abs_skew_nanoseconds, 4000000ull);
  EXPECT_EQ(lookup.signed_skew_nanoseconds, 4000000ll);
}

TEST(RobotMaskHistoryTest, HandlesOutOfOrderDuplicatesAndWindowPruning)
{
  tsdf_esdf_ros::RobotMaskHistory history(100000000ull, 16u);
  const std::uint64_t base = 5000000000ull;
  EXPECT_FALSE(history.insert(nullptr));
  EXPECT_FALSE(history.insert(makeMask(0u, 1u)));

  ASSERT_TRUE(history.insert(makeMask(base + 40000000ull, 2u)));
  ASSERT_TRUE(history.insert(makeMask(base + 20000000ull, 1u)));
  ASSERT_TRUE(history.insert(makeMask(base + 40000000ull, 3u)));
  EXPECT_EQ(history.size(), 2u);

  tsdf_esdf_ros::RobotMaskLookupResult lookup;
  ASSERT_TRUE(history.findNearest(base + 40000000ull, &lookup));
  EXPECT_EQ(lookup.mask->sequence, 3u);

  // Advance past the 100 ms retention window; older entries are pruned.
  ASSERT_TRUE(history.insert(makeMask(base + 200000000ull, 4u)));
  EXPECT_EQ(history.size(), 1u);
  EXPECT_EQ(history.latestStampNanoseconds(), base + 200000000ull);
}

TEST(RobotMaskHistoryTest, ResetsHistoryOnBackwardClockJump)
{
  tsdf_esdf_ros::RobotMaskHistory history(500000000ull, 32u);
  ASSERT_TRUE(history.insert(makeMask(10000000000ull, 1u)));
  ASSERT_TRUE(history.insert(makeMask(10100000000ull, 2u)));
  EXPECT_EQ(history.size(), 2u);

  // Clock jumps back by more than the retention window (e.g. simulator reset).
  ASSERT_TRUE(history.insert(makeMask(1000000000ull, 3u)));
  EXPECT_EQ(history.size(), 1u);
  EXPECT_EQ(history.latestStampNanoseconds(), 1000000000ull);
}

}  // namespace
