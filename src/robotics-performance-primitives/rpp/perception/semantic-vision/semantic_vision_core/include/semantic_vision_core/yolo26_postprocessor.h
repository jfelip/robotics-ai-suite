// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__YOLO26_POSTPROCESSOR_H_
#define SEMANTIC_VISION_CORE__YOLO26_POSTPROCESSOR_H_

#include <vector>

#include "semantic_vision_core/batch_tensor_splitter.h"
#include "semantic_vision_core/coordinate_mapper.h"
#include "semantic_vision_core/inference_types.h"
#include "semantic_vision_core/mask_decoder.h"
#include "semantic_vision_core/pipeline_config.h"
#include "semantic_vision_core/roi_mask_builder.h"
#include "semantic_vision_core/status.h"
#include "semantic_vision_core/yolo26_decoder.h"

namespace semantic_vision
{

class Yolo26Postprocessor final
{
public:
  explicit Yolo26Postprocessor(const PipelineConfig & config);

  Status process(
    const std::vector<RawTensor> & batch_outputs, const std::vector<LetterboxInfo> & letterboxes,
    std::vector<InferenceResult> & results, StageTimings & total_timings) const;

private:
  Status process_one(const std::vector<RawTensor> & outputs, InferenceResult & result) const;

  Status build_instance(
    const DetectionCandidate & candidate, const RawTensor & prototypes,
    const LetterboxInfo & letterbox, StageTimings & timings, InstanceResult & output) const;

  PipelineConfig config_;
  BatchTensorSplitter splitter_;
  Yolo26Decoder decoder_;
  MaskDecoder mask_decoder_;
  CoordinateMapper coordinate_mapper_;
  RoiMaskBuilder roi_mask_builder_;
};

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__YOLO26_POSTPROCESSOR_H_
