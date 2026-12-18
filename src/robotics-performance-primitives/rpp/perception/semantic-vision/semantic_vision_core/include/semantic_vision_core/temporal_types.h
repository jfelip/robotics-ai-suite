// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__TEMPORAL_TYPES_H_
#define SEMANTIC_VISION_CORE__TEMPORAL_TYPES_H_

#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include "semantic_vision_core/inference_types.h"

namespace semantic_vision
{

constexpr std::size_t kNoTemporalSourceIndex = std::numeric_limits<std::size_t>::max();

struct TemporalFrameContext
{
  std::int64_t timestamp_ns = 0;
  bool reset = false;
};

struct TemporalInstance
{
  int track_id = -1;
  std::size_t source_index = 0U;
  bool observed = true;
  int age = 1;
  int missed_frames = 0;
  int observed_class_id = -1;
  float observed_class_confidence = 0.0F;
  int stabilized_class_id = -1;
  float stabilized_class_confidence = 0.0F;
  std::size_t class_history_size = 0U;
  InstanceResult instance;
};

struct RetainedTrackState
{
  int track_id = -1;
  int stabilized_class_id = -1;
  int age = 1;
  int missed_frames = 0;
  std::size_t class_history_size = 0U;
};

struct TemporalFusionResult
{
  bool stabilized = false;
  std::vector<TemporalInstance> instances;
  std::vector<RetainedTrackState> retained_tracks;
};

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__TEMPORAL_TYPES_H_
