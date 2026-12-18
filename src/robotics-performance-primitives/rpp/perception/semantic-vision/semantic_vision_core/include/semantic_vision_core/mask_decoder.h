// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__MASK_DECODER_H_
#define SEMANTIC_VISION_CORE__MASK_DECODER_H_

#include "semantic_vision_core/inference_types.h"
#include "semantic_vision_core/mask_types.h"
#include "semantic_vision_core/status.h"

namespace semantic_vision
{

class MaskDecoder final
{
public:
  MaskDecoder(int model_width, int model_height);

  Status decode(
    const DetectionCandidate & candidate, const RawTensor & prototypes,
    ProbabilityMask & output) const;

private:
  int model_width_;
  int model_height_;
};

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__MASK_DECODER_H_
