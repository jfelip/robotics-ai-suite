// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__MULTIVIEW_COHORT_ASSEMBLER_H_
#define SEMANTIC_VISION_CORE__MULTIVIEW_COHORT_ASSEMBLER_H_

#include <cstdint>
#include <deque>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "semantic_vision_core/status.h"

namespace semantic_vision
{

enum class MultiviewCohortState
{
  kComplete,
  kPartial3,
  kPartial2,
  kSingleViewPartial,
};

struct FinalizedMultiviewCohort
{
  std::uint64_t cohort_id = 0U;
  MultiviewCohortState state = MultiviewCohortState::kSingleViewPartial;
  std::vector<std::string> camera_ids;
  std::vector<std::string> missing_camera_ids;
};

class MultiviewCohortAssembler final
{
public:
  MultiviewCohortAssembler(
    const std::vector<std::string> & expected_camera_ids, std::int64_t wait_timeout_ms);

  Status validate() const;

  void reset();

  Status add(
    std::uint64_t cohort_id, const std::string & camera_id, std::int64_t arrival_time_ms,
    bool & accepted, std::vector<FinalizedMultiviewCohort> & finalized);

  std::vector<FinalizedMultiviewCohort> expire(std::int64_t current_time_ms);

  std::size_t pending_cohort_count() const;

private:
  struct PendingCohort
  {
    std::int64_t first_arrival_time_ms = 0;
    std::set<std::string> camera_ids;
  };

  FinalizedMultiviewCohort finalize(std::uint64_t cohort_id, const PendingCohort & pending) const;
  void remember_finalized(std::uint64_t cohort_id);

  std::vector<std::string> expected_camera_ids_;
  std::set<std::string> expected_camera_set_;
  std::int64_t wait_timeout_ms_ = 0;
  std::map<std::uint64_t, PendingCohort> pending_;
  std::set<std::uint64_t> finalized_ids_;
  std::deque<std::uint64_t> finalized_order_;
};

const char * multiview_cohort_state_name(MultiviewCohortState state);

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__MULTIVIEW_COHORT_ASSEMBLER_H_
