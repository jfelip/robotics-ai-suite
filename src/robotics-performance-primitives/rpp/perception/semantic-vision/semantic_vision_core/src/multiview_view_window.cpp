// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_core/multiview_view_window.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>

namespace semantic_vision
{

MultiviewViewWindow::MultiviewViewWindow(
  const std::vector<std::string> & expected_camera_ids, double maximum_span_ms,
  std::size_t history_per_camera)
: expected_camera_ids_(expected_camera_ids),
  maximum_span_ms_(maximum_span_ms),
  history_per_camera_(history_per_camera)
{
  for (const std::string & camera_id : expected_camera_ids_) {
    history_[camera_id] = {};
  }
}

Status MultiviewViewWindow::validate() const
{
  const std::set<std::string> unique(expected_camera_ids_.begin(), expected_camera_ids_.end());
  if (expected_camera_ids_.empty() || expected_camera_ids_.size() > 4U) {
    return Status::error(
      StatusCode::kInvalidArgument, "one to four expected view-window cameras are required");
  }
  if (unique.size() != expected_camera_ids_.size() || unique.count("") != 0U) {
    return Status::error(
      StatusCode::kInvalidArgument, "view-window camera identities must be nonempty and unique");
  }
  if (!std::isfinite(maximum_span_ms_)) {
    return Status::error(StatusCode::kInvalidArgument, "view-window maximum span must be finite");
  }
  if (history_per_camera_ == 0U || history_per_camera_ > 16U) {
    return Status::error(
      StatusCode::kInvalidArgument, "view-window history must contain one to sixteen samples");
  }
  return Status::ok();
}

Status MultiviewViewWindow::update(const MultiviewWindowMember & member, bool & accepted)
{
  accepted = false;
  const Status configuration_status = validate();
  if (!configuration_status.is_ok()) {
    return configuration_status;
  }
  auto found = history_.find(member.camera_id);
  if (found == history_.end()) {
    return Status::error(StatusCode::kInvalidArgument, "view-window member camera is not expected");
  }
  if (member.source_stamp_ns <= 0) {
    return Status::error(
      StatusCode::kInvalidArgument, "view-window source timestamp must be positive");
  }
  std::vector<MultiviewWindowMember> & history = found->second;
  const auto duplicate =
    std::find_if(history.begin(), history.end(), [&member](const MultiviewWindowMember & existing) {
      return existing.source_stamp_ns == member.source_stamp_ns &&
             existing.source_cohort_id == member.source_cohort_id;
    });
  if (duplicate != history.end()) {
    return Status::ok();
  }
  history.push_back(member);
  std::sort(
    history.begin(), history.end(),
    [](const MultiviewWindowMember & first, const MultiviewWindowMember & second) {
      if (first.source_stamp_ns != second.source_stamp_ns) {
        return first.source_stamp_ns < second.source_stamp_ns;
      }
      return first.source_cohort_id < second.source_cohort_id;
    });
  if (history.size() > history_per_camera_) {
    history.erase(
      history.begin(),
      history.begin() + static_cast<std::ptrdiff_t>(history.size() - history_per_camera_));
  }
  accepted = true;
  return Status::ok();
}

Status MultiviewViewWindow::clear_camera(const std::string & camera_id)
{
  const auto found = history_.find(camera_id);
  if (found == history_.end()) {
    return Status::error(
      StatusCode::kInvalidArgument, "cannot clear an unexpected view-window camera");
  }
  found->second.clear();
  return Status::ok();
}

MultiviewViewWindowSelection MultiviewViewWindow::select() const { return select_after({}); }

MultiviewViewWindowSelection MultiviewViewWindow::select_latest_available() const
{
  MultiviewViewWindowSelection output;
  std::int64_t oldest = 0;
  std::int64_t newest = 0;
  for (const std::string & camera_id : expected_camera_ids_) {
    const auto found = history_.find(camera_id);
    if (found == history_.end() || found->second.empty()) {
      continue;
    }
    const MultiviewWindowMember & member = found->second.back();
    output.members.push_back(member);
    if (output.members.size() == 1U) {
      oldest = member.source_stamp_ns;
      newest = member.source_stamp_ns;
    } else {
      oldest = std::min(oldest, member.source_stamp_ns);
      newest = std::max(newest, member.source_stamp_ns);
    }
  }
  output.ready = !output.members.empty();
  output.span_ms = static_cast<double>(newest - oldest) / 1000000.0;
  return output;
}

MultiviewViewWindowSelection MultiviewViewWindow::select_after(
  const std::map<std::string, std::int64_t> & minimum_source_stamps_ns) const
{
  MultiviewViewWindowSelection best;
  std::vector<MultiviewWindowMember> current;
  current.reserve(expected_camera_ids_.size());
  std::int64_t best_newest_stamp = std::numeric_limits<std::int64_t>::min();
  evaluate_combinations(0U, current, best, best_newest_stamp, minimum_source_stamps_ns);
  return best;
}

void MultiviewViewWindow::evaluate_combinations(
  std::size_t camera_index, std::vector<MultiviewWindowMember> & current,
  MultiviewViewWindowSelection & best, std::int64_t & best_newest_stamp,
  const std::map<std::string, std::int64_t> & minimum_source_stamps_ns) const
{
  if (camera_index < expected_camera_ids_.size()) {
    const auto found = history_.find(expected_camera_ids_[camera_index]);
    if (found == history_.end() || found->second.empty()) {
      return;
    }
    for (const MultiviewWindowMember & member : found->second) {
      const auto minimum = minimum_source_stamps_ns.find(member.camera_id);
      if (minimum != minimum_source_stamps_ns.end() && member.source_stamp_ns <= minimum->second) {
        continue;
      }
      current.push_back(member);
      evaluate_combinations(
        camera_index + 1U, current, best, best_newest_stamp, minimum_source_stamps_ns);
      current.pop_back();
    }
    return;
  }

  std::int64_t oldest = current.front().source_stamp_ns;
  std::int64_t newest = current.front().source_stamp_ns;
  for (const MultiviewWindowMember & member : current) {
    oldest = std::min(oldest, member.source_stamp_ns);
    newest = std::max(newest, member.source_stamp_ns);
  }
  const double span_ms = static_cast<double>(newest - oldest) / 1000000.0;
  if (maximum_span_ms_ >= 0.0 && span_ms > maximum_span_ms_) {
    return;
  }
  const bool newer = newest > best_newest_stamp;
  const bool tighter_at_same_time =
    newest == best_newest_stamp && (!best.ready || span_ms < best.span_ms);
  if (!newer && !tighter_at_same_time) {
    return;
  }
  best.ready = true;
  best.span_ms = span_ms;
  best.members = current;
  best_newest_stamp = newest;
}

}  // namespace semantic_vision
