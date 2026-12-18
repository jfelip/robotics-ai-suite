// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <limits>
#include <vector>

#include "semantic_vision_core/inference_scheduler.h"

TEST(InferenceSchedulerTest, SelectsFreshStreamsInRoundRobinOrder)
{
  const std::vector<semantic_vision::StreamSequenceState> streams{
    {true, 3U, 3U},
    {true, 5U, 4U},
    {true, 7U, 6U},
    {false, 0U, 0U},
  };

  EXPECT_EQ(semantic_vision::select_round_robin_fresh_stream(streams, 0U), 1U);
  EXPECT_EQ(semantic_vision::select_round_robin_fresh_stream(streams, 2U), 2U);
  EXPECT_EQ(semantic_vision::select_round_robin_fresh_stream(streams, 3U), 1U);
}

TEST(InferenceSchedulerTest, ReportsNoFreshSequentialStream)
{
  const std::vector<semantic_vision::StreamSequenceState> streams{
    {true, 3U, 3U},
    {false, 0U, 0U},
  };

  EXPECT_EQ(
    semantic_vision::select_round_robin_fresh_stream(streams, 0U),
    std::numeric_limits<std::size_t>::max());
}

TEST(InferenceSchedulerTest, SkipsFreshRateLimitedStreams)
{
  const std::vector<semantic_vision::StreamSequenceState> streams{
    {true, 3U, 2U, false},
    {true, 5U, 4U, true},
    {true, 7U, 6U, false},
  };

  EXPECT_EQ(semantic_vision::select_round_robin_fresh_stream(streams, 0U), 1U);
  EXPECT_EQ(semantic_vision::select_round_robin_fresh_stream(streams, 2U), 1U);
}

TEST(InferenceSchedulerTest, BatchWaitsUntilEverySlotIsFresh)
{
  const std::vector<semantic_vision::StreamSequenceState> partial{
    {true, 3U, 2U},
    {true, 5U, 5U},
    {false, 0U, 0U},
    {true, 9U, 8U},
  };

  const semantic_vision::StaticBatchFreshness result =
    semantic_vision::evaluate_wait_for_all_fresh_batch(partial);

  EXPECT_FALSE(result.ready);
  EXPECT_EQ(result.fresh_slot_count, 2U);
  EXPECT_EQ(result.stale_slot_count, 1U);
  EXPECT_EQ(result.missing_slot_count, 1U);
  EXPECT_EQ(result.rate_limited_slot_count, 0U);
}

TEST(InferenceSchedulerTest, BatchRunsOnlyWithFourFreshSlots)
{
  const std::vector<semantic_vision::StreamSequenceState> fresh{
    {true, 3U, 2U},
    {true, 5U, 4U},
    {true, 7U, 6U},
    {true, 9U, 8U},
  };

  const semantic_vision::StaticBatchFreshness result =
    semantic_vision::evaluate_wait_for_all_fresh_batch(fresh);

  EXPECT_TRUE(result.ready);
  EXPECT_EQ(result.fresh_slot_count, 4U);
  EXPECT_EQ(result.stale_slot_count, 0U);
  EXPECT_EQ(result.missing_slot_count, 0U);
  EXPECT_EQ(result.rate_limited_slot_count, 0U);
}

TEST(InferenceSchedulerTest, BatchWaitsForRateLimitedFreshSlot)
{
  const std::vector<semantic_vision::StreamSequenceState> streams{
    {true, 3U, 2U, true},
    {true, 5U, 4U, false},
  };

  const semantic_vision::StaticBatchFreshness result =
    semantic_vision::evaluate_wait_for_all_fresh_batch(streams);

  EXPECT_FALSE(result.ready);
  EXPECT_EQ(result.fresh_slot_count, 1U);
  EXPECT_EQ(result.rate_limited_slot_count, 1U);
}

TEST(InferenceSchedulerTest, SelectsNewestCaptureCohortWithinSpan)
{
  const std::vector<std::vector<semantic_vision::CohortCandidate>> streams{
    {{1000000, 1U}, {51000000, 2U}},
    {{2000000, 1U}, {49000000, 2U}},
    {{3000000, 1U}, {53000000, 2U}},
    {{4000000, 1U}, {50000000, 2U}},
  };

  const semantic_vision::CohortSelection result =
    semantic_vision::select_newest_capture_cohort(streams, 5000000);

  ASSERT_TRUE(result.ready);
  ASSERT_EQ(result.candidate_indices.size(), 4U);
  EXPECT_EQ(result.candidate_indices[0], 1U);
  EXPECT_EQ(result.candidate_indices[1], 1U);
  EXPECT_EQ(result.candidate_indices[2], 1U);
  EXPECT_EQ(result.candidate_indices[3], 1U);
  EXPECT_EQ(result.capture_span_ns, 4000000);
}

TEST(InferenceSchedulerTest, RejectsOutOfToleranceOrIncompleteCohort)
{
  const std::vector<std::vector<semantic_vision::CohortCandidate>> out_of_span{
    {{1000000, 1U}},
    {{20000000, 1U}},
  };
  EXPECT_FALSE(semantic_vision::select_newest_capture_cohort(out_of_span, 5000000).ready);

  const std::vector<std::vector<semantic_vision::CohortCandidate>> incomplete{
    {{1000000, 1U}},
    {},
  };
  EXPECT_FALSE(semantic_vision::select_newest_capture_cohort(incomplete, 5000000).ready);
}
