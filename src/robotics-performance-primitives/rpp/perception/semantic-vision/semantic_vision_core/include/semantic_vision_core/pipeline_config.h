// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__PIPELINE_CONFIG_H_
#define SEMANTIC_VISION_CORE__PIPELINE_CONFIG_H_

#include <cstddef>
#include <string>
#include <vector>

#include "semantic_vision_core/inference_types.h"

namespace semantic_vision
{

struct PipelineConfig
{
  std::string models_dir;
  std::string model_directory = "yolo26n-seg-fp16";
  std::string model_file = "yolo26n-seg";
  std::string model_precision = "fp16";
  std::string device = "CPU";
  bool allow_cpu_fallback = false;
  // Empty disables persistent OpenVINO compiled-model caching.
  std::string openvino_cache_dir;
  std::size_t request_count = 1U;
  int batch = 1;
  int input_width = 640;
  int input_height = 640;
  int pad_value = 114;
  OutputMode output_mode = OutputMode::kRaw;
  float confidence_threshold = 0.25F;
  int class_count = 80;
  // Optional raw-model-category to semantic-class mapping. Empty is identity.
  std::vector<int> raw_to_semantic_class_ids;
  // Duplicate end-to-end proposals are suppressed within one semantic class.
  float nms_iou_threshold = 0.7F;
  // Quality scoring may inspect extremely low-confidence quantized rows.
  // Production keeps this false so malformed accepted rows fail loudly.
  bool skip_invalid_candidates = false;
  // Empty preserves all classes. A populated mask filters candidates before
  // coordinate and mask work.
  std::vector<bool> enabled_classes;
  float mask_threshold = 0.5F;
};

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__PIPELINE_CONFIG_H_
