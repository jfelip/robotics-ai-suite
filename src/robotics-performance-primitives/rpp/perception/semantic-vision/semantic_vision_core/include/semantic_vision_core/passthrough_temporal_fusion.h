// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__PASSTHROUGH_TEMPORAL_FUSION_H_
#define SEMANTIC_VISION_CORE__PASSTHROUGH_TEMPORAL_FUSION_H_

#include "semantic_vision_core/inference_types.h"
#include "semantic_vision_core/status.h"
#include "semantic_vision_core/temporal_types.h"

namespace semantic_vision
{

class PassthroughTemporalFusion
{
public:
  Status update(const InferenceResult & inference, TemporalFusionResult & result) const;

  void reset();
};

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__PASSTHROUGH_TEMPORAL_FUSION_H_
