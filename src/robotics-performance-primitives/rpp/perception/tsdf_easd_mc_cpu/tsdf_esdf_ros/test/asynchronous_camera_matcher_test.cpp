// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <stdexcept>
#include <tsdf_esdf_ros/asynchronous_camera_matcher.hpp>
#include <vector>

namespace
{

tsdf_esdf_ros::QueuedCameraSample<int> sample(
  std::uint64_t sequence, std::uint64_t stamp, std::uint64_t epoch = 1u)
{
  tsdf_esdf_ros::QueuedCameraSample<int> value;
  value.payload = static_cast<int>(sequence);
  value.source_sequence = sequence;
  value.source_stamp_nanoseconds = stamp;
  value.arrival_stamp_nanoseconds = stamp + 1u;
  value.provider_epoch = epoch;
  return value;
}

}  // namespace

TEST(AsynchronousCameraMatcher, RejectsZeroSkewBound)
{
  EXPECT_THROW(tsdf_esdf_ros::AsynchronousCameraMatcher<int>(0u), std::invalid_argument);
}

TEST(AsynchronousCameraMatcher, SelectsLowestSkewCohortAndConsumesIt)
{
  tsdf_esdf_ros::BoundedCameraQueue<int> first(3u);
  tsdf_esdf_ros::BoundedCameraQueue<int> second(3u);
  EXPECT_TRUE(first.push(sample(1u, 100u)));
  EXPECT_TRUE(first.push(sample(2u, 200u)));
  EXPECT_TRUE(second.push(sample(3u, 110u)));
  EXPECT_TRUE(second.push(sample(4u, 201u)));
  std::vector<tsdf_esdf_ros::BoundedCameraQueue<int> *> queues = {&first, &second};
  tsdf_esdf_ros::AsynchronousCameraMatcher<int> matcher(20u);
  tsdf_esdf_ros::MatchedCameraCohort<int> result;
  EXPECT_TRUE(matcher.match(queues, &result));
  ASSERT_EQ(result.samples.size(), 2u);
  EXPECT_EQ(result.samples[0].payload, 2);
  EXPECT_EQ(result.samples[1].payload, 4);
  EXPECT_EQ(result.measured_skew_nanoseconds, 1u);
  ASSERT_EQ(first.size(), 1u);
  ASSERT_EQ(second.size(), 1u);
  EXPECT_EQ(first.front().payload, 1);
  EXPECT_EQ(second.front().payload, 3);
}

TEST(AsynchronousCameraMatcher, RejectsSkewAndMixedProviderEpoch)
{
  tsdf_esdf_ros::BoundedCameraQueue<int> first(2u);
  tsdf_esdf_ros::BoundedCameraQueue<int> second(2u);
  EXPECT_TRUE(first.push(sample(1u, 100u, 1u)));
  EXPECT_TRUE(second.push(sample(2u, 105u, 2u)));
  std::vector<tsdf_esdf_ros::BoundedCameraQueue<int> *> queues = {&first, &second};
  tsdf_esdf_ros::AsynchronousCameraMatcher<int> matcher(10u);
  tsdf_esdf_ros::MatchedCameraCohort<int> result;
  EXPECT_FALSE(matcher.match(queues, &result));
  EXPECT_EQ(first.size(), 1u);
  EXPECT_EQ(second.size(), 1u);
}

TEST(AsynchronousCameraMatcher, CanPreferNewestValidCohort)
{
  tsdf_esdf_ros::BoundedCameraQueue<int> first(3u);
  tsdf_esdf_ros::BoundedCameraQueue<int> second(3u);
  EXPECT_TRUE(first.push(sample(1u, 100u)));
  EXPECT_TRUE(first.push(sample(2u, 200u)));
  EXPECT_TRUE(second.push(sample(3u, 100u)));
  EXPECT_TRUE(second.push(sample(4u, 210u)));
  std::vector<tsdf_esdf_ros::BoundedCameraQueue<int> *> queues = {&first, &second};
  tsdf_esdf_ros::AsynchronousCameraMatcher<int> matcher(20u, true);
  tsdf_esdf_ros::MatchedCameraCohort<int> result;
  EXPECT_TRUE(matcher.match(queues, &result));
  ASSERT_EQ(result.samples.size(), 2u);
  EXPECT_EQ(result.samples[0].payload, 2);
  EXPECT_EQ(result.samples[1].payload, 4);
}
