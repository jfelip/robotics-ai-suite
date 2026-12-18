// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <stdexcept>
#include <tsdf_esdf_ros/bounded_camera_queue.hpp>

namespace
{

tsdf_esdf_ros::QueuedCameraSample<int> sample(std::uint64_t sequence, std::uint64_t stamp)
{
  tsdf_esdf_ros::QueuedCameraSample<int> value;
  value.payload = static_cast<int>(sequence);
  value.source_sequence = sequence;
  value.source_stamp_nanoseconds = stamp;
  value.arrival_stamp_nanoseconds = stamp + 1u;
  value.provider_epoch = 1u;
  return value;
}

}  // namespace

TEST(BoundedCameraQueue, RejectsZeroCapacity)
{
  EXPECT_THROW((tsdf_esdf_ros::BoundedCameraQueue<int>(0u)), std::invalid_argument);
}

TEST(BoundedCameraQueue, IsBoundedAndEvictsOldest)
{
  tsdf_esdf_ros::BoundedCameraQueue<int> queue(2u);
  EXPECT_TRUE(queue.push(sample(1u, 10u)));
  EXPECT_TRUE(queue.push(sample(2u, 20u)));
  EXPECT_TRUE(queue.push(sample(3u, 30u)));
  EXPECT_EQ(queue.size(), 2u);
  EXPECT_EQ(queue.front().payload, 2);
  EXPECT_EQ(queue.back().payload, 3);
  EXPECT_EQ(queue.counters().evicted, 1u);
}

TEST(BoundedCameraQueue, CountsDuplicateOutOfOrderAndInvalidSamples)
{
  tsdf_esdf_ros::BoundedCameraQueue<int> queue(3u);
  EXPECT_TRUE(queue.push(sample(1u, 10u)));
  EXPECT_FALSE(queue.push(sample(1u, 10u)));
  EXPECT_FALSE(queue.push(sample(0u, 11u)));
  EXPECT_FALSE(queue.push(sample(2u, 9u)));
  auto invalid = sample(2u, 20u);
  invalid.provider_epoch = 0u;
  EXPECT_FALSE(queue.push(invalid));
  EXPECT_EQ(queue.counters().duplicates, 1u);
  EXPECT_EQ(queue.counters().out_of_order, 1u);
  EXPECT_EQ(queue.counters().invalid, 2u);
}

TEST(BoundedCameraQueue, ClearDropsPendingSamplesWithoutResettingCounters)
{
  tsdf_esdf_ros::BoundedCameraQueue<int> queue(2u);
  EXPECT_TRUE(queue.push(sample(1u, 10u)));
  queue.clear();
  EXPECT_TRUE(queue.empty());
  EXPECT_TRUE(queue.push(sample(1u, 10u)));
  EXPECT_EQ(queue.counters().accepted, 2u);
}

TEST(BoundedCameraQueue, DropsStaleSamplesFromTheFront)
{
  tsdf_esdf_ros::BoundedCameraQueue<int> queue(3u);
  EXPECT_TRUE(queue.push(sample(1u, 10u)));
  EXPECT_TRUE(queue.push(sample(2u, 20u)));
  EXPECT_TRUE(queue.push(sample(3u, 30u)));
  EXPECT_EQ(queue.dropStaleBefore(22u), 2u);
  EXPECT_EQ(queue.size(), 1u);
  EXPECT_EQ(queue.front().payload, 3);
  EXPECT_EQ(queue.counters().stale, 2u);
}

TEST(BoundedCameraQueue, FreshArrivalDoesNotRefreshOldSourceTimestamp)
{
  tsdf_esdf_ros::BoundedCameraQueue<int> queue(3u);
  auto delayed = sample(1u, 10u);
  delayed.arrival_stamp_nanoseconds = 1000u;
  EXPECT_TRUE(queue.push(delayed));
  EXPECT_TRUE(queue.push(sample(2u, 900u)));
  EXPECT_EQ(queue.dropStaleBefore(500u), 1u);
  EXPECT_EQ(queue.front().payload, 2);
  EXPECT_EQ(queue.counters().stale, 1u);
}

TEST(BoundedCameraQueue, SourceAgeBoundaryIsInclusive)
{
  tsdf_esdf_ros::BoundedCameraQueue<int> queue(2u);
  EXPECT_TRUE(queue.push(sample(1u, 500u)));
  EXPECT_EQ(queue.dropStaleBefore(500u), 0u);
  EXPECT_EQ(queue.dropStaleBefore(501u), 1u);
}
