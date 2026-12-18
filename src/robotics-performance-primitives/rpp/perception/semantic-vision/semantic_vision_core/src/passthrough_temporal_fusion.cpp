// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_core/passthrough_temporal_fusion.h"

namespace semantic_vision
{

Status PassthroughTemporalFusion::update(
  const InferenceResult & inference, TemporalFusionResult & result) const
{
  result.stabilized = false;
  result.instances.clear();
  result.retained_tracks.clear();
  result.instances.reserve(inference.instances.size());
  for (std::size_t index = 0U; index < inference.instances.size(); ++index) {
    TemporalInstance temporal;
    temporal.source_index = index;
    temporal.track_id = static_cast<int>(index);
    temporal.instance = inference.instances[index];
    temporal.observed_class_id = inference.instances[index].detection.class_id;
    temporal.observed_class_confidence = inference.instances[index].detection.confidence;
    temporal.stabilized_class_id = temporal.observed_class_id;
    temporal.stabilized_class_confidence = temporal.observed_class_confidence;
    temporal.class_history_size = 1U;
    result.instances.push_back(temporal);
  }
  return Status::ok();
}

void PassthroughTemporalFusion::reset() {}

}  // namespace semantic_vision
