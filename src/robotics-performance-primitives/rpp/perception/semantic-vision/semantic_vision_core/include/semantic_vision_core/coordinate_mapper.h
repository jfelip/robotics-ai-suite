// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__COORDINATE_MAPPER_H_
#define SEMANTIC_VISION_CORE__COORDINATE_MAPPER_H_

#include "semantic_vision_core/inference_types.h"
#include "semantic_vision_core/status.h"

namespace semantic_vision
{

class CoordinateMapper final
{
public:
  Status model_box_to_source(
    const DetectionCandidate & candidate, const LetterboxInfo & letterbox,
    SourceBox & output) const;
};

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__COORDINATE_MAPPER_H_
