// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__INFERENCE_SCHEDULER_H_
#define SEMANTIC_VISION_CORE__INFERENCE_SCHEDULER_H_

#include <cstddef>
#include <cstdint>
#include <vector>

namespace semantic_vision
{

struct StreamSequenceState
{
  bool has_message = false;
  std::uint64_t latest_sequence = 0U;
  std::uint64_t processed_sequence = 0U;
  bool rate_eligible = true;
};

std::size_t select_round_robin_fresh_stream(
  const std::vector<StreamSequenceState> & streams, std::size_t start_index);

struct StaticBatchFreshness
{
  bool ready = false;
  std::size_t fresh_slot_count = 0U;
  std::size_t stale_slot_count = 0U;
  std::size_t missing_slot_count = 0U;
  std::size_t rate_limited_slot_count = 0U;
};

StaticBatchFreshness evaluate_wait_for_all_fresh_batch(
  const std::vector<StreamSequenceState> & slots);

struct CohortCandidate
{
  std::int64_t timestamp_ns = 0;
  std::uint64_t sequence = 0U;
};

struct CohortSelection
{
  bool ready = false;
  std::vector<std::size_t> candidate_indices;
  std::int64_t capture_span_ns = 0;
};

CohortSelection select_newest_capture_cohort(
  const std::vector<std::vector<CohortCandidate>> & streams, std::int64_t maximum_capture_span_ns);

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__INFERENCE_SCHEDULER_H_
