// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_core/yolo26_postprocessor.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <utility>

#include "semantic_vision_core/mask_types.h"
#include "semantic_vision_core/time_utils.h"
#include "yolo26_tensor_layout.h"

namespace semantic_vision
{
namespace
{

const RawTensor * find_detection_tensor(const std::vector<RawTensor> & outputs)
{
  for (const RawTensor & tensor : outputs) {
    if (detail::has_detection_shape(tensor)) {
      return &tensor;
    }
  }
  return nullptr;
}

const RawTensor * find_prototype_tensor(
  const std::vector<RawTensor> & outputs, int model_width, int model_height)
{
  for (const RawTensor & tensor : outputs) {
    if (detail::has_prototype_shape(tensor, model_width, model_height)) {
      return &tensor;
    }
  }
  return nullptr;
}

void add_postprocess_timings(const StageTimings & source, StageTimings & destination)
{
  destination.decode_ms += source.decode_ms;
  destination.coordinate_ms += source.coordinate_ms;
  destination.mask_ms += source.mask_ms;
  destination.roi_ms += source.roi_ms;
}

float box_iou(const DetectionCandidate & first, const DetectionCandidate & second)
{
  const float intersection_width =
    std::max(0.0F, std::min(first.x2, second.x2) - std::max(first.x1, second.x1));
  const float intersection_height =
    std::max(0.0F, std::min(first.y2, second.y2) - std::max(first.y1, second.y1));
  const float intersection = intersection_width * intersection_height;
  const float first_area =
    std::max(0.0F, first.x2 - first.x1) * std::max(0.0F, first.y2 - first.y1);
  const float second_area =
    std::max(0.0F, second.x2 - second.x1) * std::max(0.0F, second.y2 - second.y1);
  const float union_area = first_area + second_area - intersection;
  return union_area > 0.0F ? intersection / union_area : 0.0F;
}

Status map_and_suppress_candidates(
  const PipelineConfig & config, std::vector<DetectionCandidate> & candidates)
{
  for (DetectionCandidate & candidate : candidates) {
    if (!config.raw_to_semantic_class_ids.empty()) {
      if (
        candidate.raw_class_id < 0 || static_cast<std::size_t>(candidate.raw_class_id) >=
                                        config.raw_to_semantic_class_ids.size()) {
        return Status::error(
          StatusCode::kInvalidArgument, "raw model category has no semantic class mapping");
      }
      candidate.class_id =
        config.raw_to_semantic_class_ids[static_cast<std::size_t>(candidate.raw_class_id)];
    }
    if (candidate.class_id < 0 || candidate.class_id >= config.class_count) {
      return Status::error(
        StatusCode::kInvalidArgument,
        "mapped semantic class is outside the configured class range");
    }
  }

  std::stable_sort(
    candidates.begin(), candidates.end(),
    [](const DetectionCandidate & first, const DetectionCandidate & second) {
      return first.confidence > second.confidence;
    });
  std::vector<DetectionCandidate> kept;
  kept.reserve(candidates.size());
  for (const DetectionCandidate & candidate : candidates) {
    const bool suppressed = std::any_of(
      kept.begin(), kept.end(), [&candidate, &config](const DetectionCandidate & accepted) {
        return candidate.class_id == accepted.class_id &&
               box_iou(candidate, accepted) > config.nms_iou_threshold;
      });
    if (!suppressed) {
      kept.push_back(candidate);
    }
  }
  candidates = std::move(kept);
  return Status::ok();
}

}  // namespace

Yolo26Postprocessor::Yolo26Postprocessor(const PipelineConfig & config)
: config_(config), mask_decoder_(config.input_width, config.input_height)
{
}

Status Yolo26Postprocessor::process(
  const std::vector<RawTensor> & batch_outputs, const std::vector<LetterboxInfo> & letterboxes,
  std::vector<InferenceResult> & results, StageTimings & total_timings) const
{
  results.clear();
  if (
    config_.batch < 1 || config_.batch > 4 ||
    letterboxes.size() != static_cast<std::size_t>(config_.batch)) {
    return Status::error(
      StatusCode::kInvalidArgument, "letterbox count does not match pipeline batch");
  }

  results.resize(letterboxes.size());
  for (std::size_t index = 0U; index < letterboxes.size(); ++index) {
    results[index].letterbox = letterboxes[index];
  }
  if (config_.output_mode == OutputMode::kRaw) {
    return Status::ok();
  }

  for (std::size_t index = 0U; index < results.size(); ++index) {
    std::vector<RawTensor> image_outputs;
    image_outputs.reserve(batch_outputs.size());
    for (const RawTensor & tensor : batch_outputs) {
      RawTensor slice;
      const Status status = splitter_.slice(tensor, letterboxes.size(), index, slice);
      if (!status.is_ok()) {
        results.clear();
        return status;
      }
      image_outputs.push_back(std::move(slice));
    }

    const Status status = process_one(image_outputs, results[index]);
    if (!status.is_ok()) {
      results.clear();
      return status;
    }
    add_postprocess_timings(results[index].timings, total_timings);
  }
  return Status::ok();
}

Status Yolo26Postprocessor::process_one(
  const std::vector<RawTensor> & outputs, InferenceResult & result) const
{
  const RawTensor * detections = find_detection_tensor(outputs);
  if (detections == nullptr) {
    return Status::error(
      StatusCode::kInternalError, "YOLO26 detection output [1,300,38] is missing");
  }

  const std::chrono::steady_clock::time_point decode_start = std::chrono::steady_clock::now();
  const int raw_class_count = config_.raw_to_semantic_class_ids.empty()
                                ? config_.class_count
                                : static_cast<int>(config_.raw_to_semantic_class_ids.size());
  Status status = decoder_.decode(
    *detections, config_.confidence_threshold, raw_class_count, result.candidates,
    config_.skip_invalid_candidates);
  if (status.is_ok()) {
    status = map_and_suppress_candidates(config_, result.candidates);
  }
  if (status.is_ok() && !config_.enabled_classes.empty()) {
    result.candidates.erase(
      std::remove_if(
        result.candidates.begin(), result.candidates.end(),
        [this](const DetectionCandidate & candidate) {
          return candidate.class_id < 0 || candidate.class_id >= config_.class_count ||
                 !config_.enabled_classes[static_cast<std::size_t>(candidate.class_id)];
        }),
      result.candidates.end());
  }
  const std::chrono::steady_clock::time_point decode_end = std::chrono::steady_clock::now();
  result.timings.decode_ms = elapsed_ms(decode_start, decode_end);
  if (!status.is_ok() || config_.output_mode == OutputMode::kCandidates) {
    return status;
  }

  const RawTensor * prototypes =
    find_prototype_tensor(outputs, config_.input_width, config_.input_height);
  if (prototypes == nullptr) {
    return Status::error(
      StatusCode::kInternalError, "YOLO26 prototype output [1,32,H/4,W/4] is missing");
  }

  result.instances.reserve(result.candidates.size());
  for (const DetectionCandidate & candidate : result.candidates) {
    InstanceResult instance;
    status = build_instance(candidate, *prototypes, result.letterbox, result.timings, instance);
    if (status.code() == StatusCode::kNotFound) {
      continue;
    }
    if (!status.is_ok()) {
      result.instances.clear();
      return status;
    }
    result.instances.push_back(std::move(instance));
  }
  return Status::ok();
}

Status Yolo26Postprocessor::build_instance(
  const DetectionCandidate & candidate, const RawTensor & prototypes,
  const LetterboxInfo & letterbox, StageTimings & timings, InstanceResult & output) const
{
  output = InstanceResult();
  std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
  Status status = coordinate_mapper_.model_box_to_source(candidate, letterbox, output.source_box);
  std::chrono::steady_clock::time_point end = std::chrono::steady_clock::now();
  timings.coordinate_ms += elapsed_ms(start, end);
  if (!status.is_ok()) {
    return status;
  }

  ProbabilityMask probability;
  start = std::chrono::steady_clock::now();
  status = mask_decoder_.decode(candidate, prototypes, probability);
  end = std::chrono::steady_clock::now();
  timings.mask_ms += elapsed_ms(start, end);
  if (!status.is_ok()) {
    return status;
  }

  RoiMask roi;
  start = std::chrono::steady_clock::now();
  status =
    roi_mask_builder_.build(probability, letterbox, output.source_box, config_.mask_threshold, roi);
  end = std::chrono::steady_clock::now();
  timings.roi_ms += elapsed_ms(start, end);
  if (!status.is_ok()) {
    return status;
  }

  output.detection = candidate;
  output.roi_x = roi.x;
  output.roi_y = roi.y;
  output.pre_erosion_roi_mask = roi.mask;
  output.roi_mask = roi.mask;
  return Status::ok();
}

}  // namespace semantic_vision
