// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__MULTIVIEW_VIEW_WINDOW_H_
#define SEMANTIC_VISION_CORE__MULTIVIEW_VIEW_WINDOW_H_

#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "semantic_vision_core/status.h"

namespace semantic_vision
{

struct MultiviewWindowMember
{
  std::string camera_id;
  std::int64_t source_stamp_ns = 0;
  std::uint64_t source_cohort_id = 0U;
};

struct MultiviewViewWindowSelection
{
  bool ready = false;
  double span_ms = 0.0;
  std::vector<MultiviewWindowMember> members;
};

class MultiviewViewWindow final
{
public:
  MultiviewViewWindow(
    const std::vector<std::string> & expected_camera_ids, double maximum_span_ms,
    std::size_t history_per_camera = 4U);

  Status validate() const;

  Status update(const MultiviewWindowMember & member, bool & accepted);

  Status clear_camera(const std::string & camera_id);

  MultiviewViewWindowSelection select() const;

  MultiviewViewWindowSelection select_latest_available() const;

  MultiviewViewWindowSelection select_after(
    const std::map<std::string, std::int64_t> & minimum_source_stamps_ns) const;

private:
  void evaluate_combinations(
    std::size_t camera_index, std::vector<MultiviewWindowMember> & current,
    MultiviewViewWindowSelection & best, std::int64_t & best_newest_stamp,
    const std::map<std::string, std::int64_t> & minimum_source_stamps_ns) const;

  std::vector<std::string> expected_camera_ids_;
  double maximum_span_ms_ = 0.0;
  std::size_t history_per_camera_ = 0U;
  std::map<std::string, std::vector<MultiviewWindowMember>> history_;
};

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__MULTIVIEW_VIEW_WINDOW_H_
