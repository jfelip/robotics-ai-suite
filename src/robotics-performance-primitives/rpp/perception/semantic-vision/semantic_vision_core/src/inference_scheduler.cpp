// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_core/inference_scheduler.h"

#include <algorithm>
#include <limits>

namespace semantic_vision
{

std::size_t select_round_robin_fresh_stream(
  const std::vector<StreamSequenceState> & streams, const std::size_t start_index)
{
  if (streams.empty()) {
    return std::numeric_limits<std::size_t>::max();
  }
  for (std::size_t offset = 0U; offset < streams.size(); ++offset) {
    const std::size_t index = (start_index + offset) % streams.size();
    if (
      streams[index].has_message &&
      streams[index].latest_sequence != streams[index].processed_sequence &&
      streams[index].rate_eligible) {
      return index;
    }
  }
  return std::numeric_limits<std::size_t>::max();
}

StaticBatchFreshness evaluate_wait_for_all_fresh_batch(
  const std::vector<StreamSequenceState> & slots)
{
  StaticBatchFreshness output;
  if (slots.empty()) {
    return output;
  }
  for (const StreamSequenceState & slot : slots) {
    if (!slot.has_message) {
      ++output.missing_slot_count;
    } else if (slot.latest_sequence == slot.processed_sequence) {
      ++output.stale_slot_count;
    } else if (!slot.rate_eligible) {
      ++output.rate_limited_slot_count;
    } else {
      ++output.fresh_slot_count;
    }
  }
  output.ready = output.fresh_slot_count == slots.size();
  return output;
}

CohortSelection select_newest_capture_cohort(
  const std::vector<std::vector<CohortCandidate>> & streams,
  const std::int64_t maximum_capture_span_ns)
{
  CohortSelection output;
  if (streams.empty() || maximum_capture_span_ns < 0) {
    return output;
  }
  for (const std::vector<CohortCandidate> & stream : streams) {
    if (stream.empty()) {
      return output;
    }
  }

  std::vector<std::size_t> indices(streams.size(), 0U);
  std::int64_t best_minimum = std::numeric_limits<std::int64_t>::min();
  std::int64_t best_maximum = std::numeric_limits<std::int64_t>::min();
  bool combinations_remain = true;
  while (combinations_remain) {
    std::int64_t minimum = std::numeric_limits<std::int64_t>::max();
    std::int64_t maximum = std::numeric_limits<std::int64_t>::min();
    for (std::size_t stream = 0U; stream < streams.size(); ++stream) {
      const std::int64_t stamp = streams[stream][indices[stream]].timestamp_ns;
      minimum = std::min(minimum, stamp);
      maximum = std::max(maximum, stamp);
    }
    if (
      maximum - minimum <= maximum_capture_span_ns &&
      (!output.ready || minimum > best_minimum ||
       (minimum == best_minimum && maximum > best_maximum))) {
      output.ready = true;
      output.candidate_indices = indices;
      output.capture_span_ns = maximum - minimum;
      best_minimum = minimum;
      best_maximum = maximum;
    }

    combinations_remain = false;
    for (std::size_t stream = 0U; stream < streams.size(); ++stream) {
      ++indices[stream];
      if (indices[stream] < streams[stream].size()) {
        combinations_remain = true;
        break;
      }
      indices[stream] = 0U;
    }
  }
  return output;
}

}  // namespace semantic_vision
