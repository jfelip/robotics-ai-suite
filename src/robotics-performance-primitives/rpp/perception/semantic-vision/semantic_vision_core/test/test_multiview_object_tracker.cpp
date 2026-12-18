// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cstdint>
#include <string>
#include <vector>

#include "semantic_vision_core/multiview_object_tracker.h"

namespace semantic_vision
{
namespace
{

MultiviewObjectHypothesis hypothesis(
  int class_id, const std::string & class_name, double x, double y = 0.0, bool ambiguous = false,
  bool unresolved = false)
{
  MultiviewObjectHypothesis value;
  value.class_id = class_id;
  value.class_name = class_name;
  value.geometry_valid = true;
  value.association_ambiguous = ambiguous;
  value.identity_unresolved = unresolved;
  value.arithmetic_centroid = cv::Vec3d(x, y, 0.5);
  value.pca_obb.pose.position = value.arithmetic_centroid;
  value.pca_obb.size = cv::Vec3d(0.1, 0.1, 0.1);
  return value;
}

MultiviewObjectTrackerUpdate update(
  MultiviewObjectTracker & tracker, std::int64_t time_ns,
  const std::vector<MultiviewObjectHypothesis> & hypotheses)
{
  MultiviewObjectTrackerUpdate output;
  const Status status = tracker.update(time_ns, hypotheses, output);
  EXPECT_TRUE(status.is_ok()) << status.message();
  return output;
}

TEST(MultiviewObjectTrackerTest, ConfirmsAndKeepsStableName)
{
  MultiviewObjectTracker tracker;
  MultiviewObjectTrackerUpdate first = update(tracker, 0, {hypothesis(1, "apple", 0.0)});
  ASSERT_EQ(first.tracks.size(), 1U);
  EXPECT_EQ(first.tracks[0].state, MultiviewObjectTrackState::TENTATIVE);
  EXPECT_TRUE(first.tracks[0].object_name.empty());
  EXPECT_FALSE(first.tracks[0].grasp_ready);

  MultiviewObjectTrackerUpdate second =
    update(tracker, 1000000000LL, {hypothesis(1, "apple", 0.03)});
  ASSERT_EQ(second.tracks.size(), 1U);
  EXPECT_EQ(second.tracks[0].track_id, first.tracks[0].track_id);
  EXPECT_EQ(second.tracks[0].state, MultiviewObjectTrackState::CONFIRMED);
  EXPECT_EQ(second.tracks[0].object_name, "apple_01");
  EXPECT_TRUE(second.tracks[0].grasp_ready);
  EXPECT_NEAR(second.tracks[0].last_match_distance_m, 0.03, 1.0e-12);
}

TEST(MultiviewObjectTrackerTest, CoastsReassociatesAndExpires)
{
  MultiviewObjectTracker tracker;
  update(tracker, 0, {hypothesis(1, "apple", 0.0)});
  const MultiviewObjectTrackerUpdate confirmed =
    update(tracker, 1000000000LL, {hypothesis(1, "apple", 0.01)});
  const std::uint64_t track_id = confirmed.tracks[0].track_id;

  MultiviewObjectTrackerUpdate coast = update(tracker, 2000000000LL, {});
  ASSERT_EQ(coast.tracks.size(), 1U);
  EXPECT_EQ(coast.tracks[0].state, MultiviewObjectTrackState::COASTING);
  EXPECT_FALSE(coast.tracks[0].observed_now);
  EXPECT_FALSE(coast.tracks[0].grasp_ready);

  MultiviewObjectTrackerUpdate returned =
    update(tracker, 3000000000LL, {hypothesis(1, "apple", 0.02)});
  ASSERT_EQ(returned.tracks.size(), 1U);
  EXPECT_EQ(returned.tracks[0].track_id, track_id);
  EXPECT_EQ(returned.tracks[0].object_name, "apple_01");
  EXPECT_EQ(returned.tracks[0].state, MultiviewObjectTrackState::CONFIRMED);

  MultiviewObjectTrackerUpdate expired = update(tracker, 7000000001LL, {});
  EXPECT_TRUE(expired.tracks.empty());
  ASSERT_EQ(expired.expired_track_ids.size(), 1U);
  EXPECT_EQ(expired.expired_track_ids[0], track_id);
}

TEST(MultiviewObjectTrackerTest, UnknownHypothesesNeverCreateOrUpdateTracks)
{
  MultiviewObjectTracker tracker;
  MultiviewObjectTrackerUpdate unknown_only = update(
    tracker, 0,
    {hypothesis(1, "apple", 0.0, 0.0, true, false),
     hypothesis(2, "banana", 0.2, 0.0, false, true)});
  EXPECT_TRUE(unknown_only.tracks.empty());

  update(tracker, 1000000000LL, {hypothesis(1, "apple", 0.0)});
  MultiviewObjectTrackerUpdate coast =
    update(tracker, 2000000000LL, {hypothesis(1, "apple", 0.01, 0.0, true, false)});
  EXPECT_TRUE(coast.tracks.empty());
  ASSERT_EQ(coast.expired_track_ids.size(), 1U);
}

TEST(MultiviewObjectTrackerTest, UsesDeterministicNearestOneToOneMatching)
{
  MultiviewObjectTracker tracker;
  update(tracker, 0, {hypothesis(1, "apple", 0.0), hypothesis(1, "apple", 0.30)});
  MultiviewObjectTrackerUpdate result =
    update(tracker, 1000000000LL, {hypothesis(1, "apple", 0.28), hypothesis(1, "apple", 0.02)});
  ASSERT_EQ(result.tracks.size(), 2U);
  EXPECT_NEAR(result.tracks[0].latest_hypothesis.arithmetic_centroid[0], 0.02, 1.0e-12);
  EXPECT_NEAR(result.tracks[1].latest_hypothesis.arithmetic_centroid[0], 0.28, 1.0e-12);
  EXPECT_EQ(result.tracks[0].object_name, "apple_01");
  EXPECT_EQ(result.tracks[1].object_name, "apple_02");
}

TEST(MultiviewObjectTrackerTest, LargeRelocationCreatesNewTentativeTrack)
{
  MultiviewObjectTracker tracker;
  update(tracker, 0, {hypothesis(1, "apple", 0.0)});
  const MultiviewObjectTrackerUpdate result =
    update(tracker, 1000000000LL, {hypothesis(1, "apple", 0.40)});
  ASSERT_EQ(result.tracks.size(), 1U);
  EXPECT_EQ(result.tracks[0].state, MultiviewObjectTrackState::TENTATIVE);
  EXPECT_EQ(result.tracks[0].track_id, 2U);
}

TEST(MultiviewObjectTrackerTest, ResetStartsNewEpochAndRestartsNames)
{
  MultiviewObjectTracker tracker;
  update(tracker, 0, {hypothesis(1, "apple", 0.0)});
  MultiviewObjectTrackerUpdate confirmed =
    update(tracker, 1000000000LL, {hypothesis(1, "apple", 0.0)});
  EXPECT_EQ(confirmed.tracks[0].object_name, "apple_01");

  tracker.reset();
  MultiviewObjectTrackerUpdate first = update(tracker, 0, {hypothesis(1, "apple", 0.0)});
  MultiviewObjectTrackerUpdate second =
    update(tracker, 1000000000LL, {hypothesis(1, "apple", 0.0)});
  EXPECT_EQ(second.tracking_epoch, 2U);
  EXPECT_TRUE(first.reset_occurred);
  EXPECT_EQ(second.tracks[0].object_name, "apple_01");
  EXPECT_GT(second.tracks[0].track_id, confirmed.tracks[0].track_id);
}

TEST(MultiviewObjectTrackerTest, RejectsNonMonotonicTime)
{
  MultiviewObjectTracker tracker;
  update(tracker, 10, {});
  MultiviewObjectTrackerUpdate output;
  const Status status = tracker.update(9, {}, output);
  EXPECT_FALSE(status.is_ok());
  EXPECT_EQ(status.code(), StatusCode::kInvalidArgument);
}

}  // namespace
}  // namespace semantic_vision
