// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_core/multiview_cohort_assembler.h"

namespace semantic_vision
{

MultiviewCohortAssembler::MultiviewCohortAssembler(
  const std::vector<std::string> & expected_camera_ids, std::int64_t wait_timeout_ms)
: expected_camera_ids_(expected_camera_ids),
  expected_camera_set_(expected_camera_ids.begin(), expected_camera_ids.end()),
  wait_timeout_ms_(wait_timeout_ms)
{
}

Status MultiviewCohortAssembler::validate() const
{
  if (expected_camera_ids_.empty() || expected_camera_ids_.size() > 4U) {
    return Status::error(StatusCode::kInvalidArgument, "one to four expected cameras are required");
  }
  if (expected_camera_set_.size() != expected_camera_ids_.size()) {
    return Status::error(StatusCode::kInvalidArgument, "camera identities must be unique");
  }
  if (expected_camera_set_.count("") != 0U) {
    return Status::error(StatusCode::kInvalidArgument, "camera identity must not be empty");
  }
  if (wait_timeout_ms_ < 0) {
    return Status::error(StatusCode::kInvalidArgument, "cohort timeout must not be negative");
  }
  return Status::ok();
}

void MultiviewCohortAssembler::reset()
{
  pending_.clear();
  finalized_ids_.clear();
  finalized_order_.clear();
}

Status MultiviewCohortAssembler::add(
  std::uint64_t cohort_id, const std::string & camera_id, std::int64_t arrival_time_ms,
  bool & accepted, std::vector<FinalizedMultiviewCohort> & finalized)
{
  accepted = false;
  finalized.clear();
  const Status configuration_status = validate();
  if (!configuration_status.is_ok()) {
    return configuration_status;
  }
  if (cohort_id == 0U) {
    return Status::error(StatusCode::kInvalidArgument, "cohort identity must be nonzero");
  }
  if (expected_camera_set_.count(camera_id) == 0U) {
    return Status::error(StatusCode::kInvalidArgument, "camera is not part of this cohort");
  }
  if (finalized_ids_.count(cohort_id) != 0U) {
    return Status::ok();
  }

  PendingCohort & pending = pending_[cohort_id];
  if (pending.camera_ids.empty()) {
    pending.first_arrival_time_ms = arrival_time_ms;
  }
  if (!pending.camera_ids.insert(camera_id).second) {
    return Status::ok();
  }
  accepted = true;
  if (pending.camera_ids.size() == expected_camera_ids_.size()) {
    finalized.push_back(finalize(cohort_id, pending));
    pending_.erase(cohort_id);
    remember_finalized(cohort_id);
  }
  return Status::ok();
}

std::vector<FinalizedMultiviewCohort> MultiviewCohortAssembler::expire(std::int64_t current_time_ms)
{
  std::vector<FinalizedMultiviewCohort> output;
  for (auto iterator = pending_.begin(); iterator != pending_.end();) {
    const std::int64_t age_ms = current_time_ms - iterator->second.first_arrival_time_ms;
    if (age_ms < wait_timeout_ms_) {
      ++iterator;
      continue;
    }
    output.push_back(finalize(iterator->first, iterator->second));
    remember_finalized(iterator->first);
    iterator = pending_.erase(iterator);
  }
  return output;
}

std::size_t MultiviewCohortAssembler::pending_cohort_count() const { return pending_.size(); }

FinalizedMultiviewCohort MultiviewCohortAssembler::finalize(
  std::uint64_t cohort_id, const PendingCohort & pending) const
{
  FinalizedMultiviewCohort output;
  output.cohort_id = cohort_id;
  output.camera_ids.assign(pending.camera_ids.begin(), pending.camera_ids.end());
  for (const std::string & expected : expected_camera_ids_) {
    if (pending.camera_ids.count(expected) == 0U) {
      output.missing_camera_ids.push_back(expected);
    }
  }
  if (output.camera_ids.size() == expected_camera_ids_.size()) {
    output.state = MultiviewCohortState::kComplete;
  } else if (output.camera_ids.size() == 3U) {
    output.state = MultiviewCohortState::kPartial3;
  } else if (output.camera_ids.size() == 2U) {
    output.state = MultiviewCohortState::kPartial2;
  } else {
    output.state = MultiviewCohortState::kSingleViewPartial;
  }
  return output;
}

void MultiviewCohortAssembler::remember_finalized(std::uint64_t cohort_id)
{
  constexpr std::size_t kMaximumRememberedCohorts = 4096U;
  finalized_ids_.insert(cohort_id);
  finalized_order_.push_back(cohort_id);
  while (finalized_order_.size() > kMaximumRememberedCohorts) {
    finalized_ids_.erase(finalized_order_.front());
    finalized_order_.pop_front();
  }
}

const char * multiview_cohort_state_name(MultiviewCohortState state)
{
  switch (state) {
    case MultiviewCohortState::kComplete:
      return "COMPLETE";
    case MultiviewCohortState::kPartial3:
      return "PARTIAL_3";
    case MultiviewCohortState::kPartial2:
      return "PARTIAL_2";
    case MultiviewCohortState::kSingleViewPartial:
      return "SINGLE_VIEW_PARTIAL";
  }
  return "UNKNOWN";
}

}  // namespace semantic_vision
