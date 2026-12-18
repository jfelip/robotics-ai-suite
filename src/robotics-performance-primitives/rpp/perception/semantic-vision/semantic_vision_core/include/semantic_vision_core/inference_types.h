// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__INFERENCE_TYPES_H_
#define SEMANTIC_VISION_CORE__INFERENCE_TYPES_H_

#include <array>
#include <cstddef>
#include <opencv2/core/mat.hpp>
#include <string>
#include <vector>

namespace semantic_vision
{

enum class OutputMode
{
  kRaw = 0,
  kCandidates,
  kInstances
};

struct LetterboxInfo
{
  int source_width = 0;
  int source_height = 0;
  int model_width = 0;
  int model_height = 0;
  int resized_width = 0;
  int resized_height = 0;
  int pad_left = 0;
  int pad_top = 0;
  float scale = 0.0F;
};

struct RawTensor
{
  std::string name;
  std::vector<std::size_t> shape;
  std::vector<float> data;
};

struct StageTimings
{
  double preprocess_ms = 0.0;
  double inference_ms = 0.0;
  double decode_ms = 0.0;
  double coordinate_ms = 0.0;
  double mask_ms = 0.0;
  double roi_ms = 0.0;
};

struct DetectionCandidate
{
  float x1 = 0.0F;
  float y1 = 0.0F;
  float x2 = 0.0F;
  float y2 = 0.0F;
  float confidence = 0.0F;
  // Category emitted by the model. class_id is the semantic class used by
  // filtering, suppression, tracking, and ROS output.
  int raw_class_id = -1;
  int class_id = -1;
  std::array<float, 32> mask_coefficients{};
};

struct SourceBox
{
  float x1 = 0.0F;
  float y1 = 0.0F;
  float x2 = 0.0F;
  float y2 = 0.0F;
};

struct InstanceResult
{
  DetectionCandidate detection;
  SourceBox source_box;
  int roi_x = 0;
  int roi_y = 0;
  cv::Mat pre_erosion_roi_mask;
  cv::Mat roi_mask;
};

struct InferenceResult
{
  LetterboxInfo letterbox;
  StageTimings timings;
  std::vector<RawTensor> outputs;
  std::vector<DetectionCandidate> candidates;
  std::vector<InstanceResult> instances;
};

struct BatchInferenceResult
{
  StageTimings timings;
  std::vector<RawTensor> outputs;
  std::vector<InferenceResult> results;
};

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__INFERENCE_TYPES_H_
