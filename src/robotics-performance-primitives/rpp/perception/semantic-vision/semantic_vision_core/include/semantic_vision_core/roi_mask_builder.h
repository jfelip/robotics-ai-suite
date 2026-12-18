// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__ROI_MASK_BUILDER_H_
#define SEMANTIC_VISION_CORE__ROI_MASK_BUILDER_H_

#include "semantic_vision_core/inference_types.h"
#include "semantic_vision_core/mask_types.h"
#include "semantic_vision_core/status.h"

namespace semantic_vision
{

class RoiMaskBuilder final
{
public:
  Status build(
    const ProbabilityMask & probability, const LetterboxInfo & letterbox,
    const SourceBox & source_box, float threshold, RoiMask & output) const;
};

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__ROI_MASK_BUILDER_H_
