// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__YOLO26_DECODER_H_
#define SEMANTIC_VISION_CORE__YOLO26_DECODER_H_

#include <vector>

#include "semantic_vision_core/inference_types.h"
#include "semantic_vision_core/status.h"

namespace semantic_vision
{

class Yolo26Decoder final
{
public:
  Status decode(
    const RawTensor & detections, float confidence_threshold, int class_count,
    std::vector<DetectionCandidate> & output, bool skip_invalid_candidates = false) const;
};

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__YOLO26_DECODER_H_
