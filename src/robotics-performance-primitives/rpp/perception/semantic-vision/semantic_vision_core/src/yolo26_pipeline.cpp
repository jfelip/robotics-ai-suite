// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_core/yolo26_pipeline.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

#include "semantic_vision_core/model_store.h"
#include "semantic_vision_core/runtime.h"
#include "semantic_vision_core/session.h"
#include "semantic_vision_core/time_utils.h"

namespace semantic_vision
{
namespace
{

Status validate_pipeline_config(const PipelineConfig & config)
{
  if (config.batch < 1 || config.batch > 4) {
    return Status::error(
      StatusCode::kInvalidArgument, "pipeline batch must be in the range 1 to 4");
  }
  if (config.request_count < 1U || config.request_count > 2U) {
    return Status::error(StatusCode::kInvalidArgument, "pipeline request count must be one or two");
  }
  if (
    config.input_width != config.input_height ||
    (config.input_width != 320 && config.input_width != 640 && config.input_width != 1280)) {
    return Status::error(
      StatusCode::kInvalidArgument, "pipeline tensor size must be 320, 640, or 1280");
  }
  if (
    config.model_precision != "fp32" && config.model_precision != "fp16" &&
    config.model_precision != "int8") {
    return Status::error(
      StatusCode::kInvalidArgument, "pipeline model precision must be one of: fp32, fp16, int8");
  }
  if (
    !std::isfinite(config.confidence_threshold) || config.confidence_threshold < 0.0F ||
    config.confidence_threshold > 1.0F) {
    return Status::error(
      StatusCode::kInvalidArgument, "pipeline confidence threshold must be in the range 0 to 1");
  }
  if (config.class_count <= 0) {
    return Status::error(StatusCode::kInvalidArgument, "pipeline class count must be positive");
  }
  if (
    !std::isfinite(config.nms_iou_threshold) || config.nms_iou_threshold < 0.0F ||
    config.nms_iou_threshold > 1.0F) {
    return Status::error(
      StatusCode::kInvalidArgument, "pipeline NMS IoU threshold must be in the range 0 to 1");
  }
  if (std::any_of(
        config.raw_to_semantic_class_ids.begin(), config.raw_to_semantic_class_ids.end(),
        [&config](int class_id) { return class_id < 0 || class_id >= config.class_count; })) {
    return Status::error(
      StatusCode::kInvalidArgument,
      "pipeline raw-category mapping contains an invalid semantic class");
  }
  if (
    config.raw_to_semantic_class_ids.size() >
    static_cast<std::size_t>(std::numeric_limits<int>::max())) {
    return Status::error(
      StatusCode::kInvalidArgument, "pipeline raw-category mapping is too large");
  }
  if (
    !config.enabled_classes.empty() &&
    (config.enabled_classes.size() != static_cast<std::size_t>(config.class_count) ||
     std::none_of(config.enabled_classes.begin(), config.enabled_classes.end(), [](bool enabled) {
       return enabled;
     }))) {
    return Status::error(
      StatusCode::kInvalidArgument,
      "pipeline enabled-class mask must match the class count and enable a class");
  }
  if (
    !std::isfinite(config.mask_threshold) || config.mask_threshold <= 0.0F ||
    config.mask_threshold > 1.0F) {
    return Status::error(
      StatusCode::kInvalidArgument, "pipeline mask threshold must be greater than 0 and at most 1");
  }
  if (
    config.output_mode != OutputMode::kRaw && config.output_mode != OutputMode::kCandidates &&
    config.output_mode != OutputMode::kInstances) {
    return Status::error(StatusCode::kInvalidArgument, "pipeline output mode is invalid");
  }
  return Status::ok();
}

Status validate_input_shape(const std::vector<std::size_t> & shape, const PipelineConfig & config)
{
  if (shape.size() != 4U) {
    return Status::error(
      StatusCode::kOpenVinoError, "minimal pipeline requires a four-dimensional model input");
  }
  if (
    shape[0] != static_cast<std::size_t>(config.batch) || shape[1] != 3U ||
    shape[2] != static_cast<std::size_t>(config.input_height) ||
    shape[3] != static_cast<std::size_t>(config.input_width)) {
    return Status::error(
      StatusCode::kOpenVinoError, "model input shape does not match pipeline configuration");
  }
  return Status::ok();
}

}  // namespace

Yolo26Pipeline::Yolo26Pipeline(
  const PipelineConfig & config, const ModelPaths & model_paths,
  const std::string & selected_device, std::unique_ptr<Session> session)
: config_(config),
  model_paths_(model_paths),
  selected_device_(selected_device),
  preprocessor_(config.input_width, config.input_height, config.pad_value),
  session_(std::move(session)),
  postprocessor_(config),
  async_slots_(config.request_count)
{
}

Yolo26Pipeline::~Yolo26Pipeline() = default;

Status Yolo26Pipeline::create(
  const PipelineConfig & config, std::unique_ptr<Yolo26Pipeline> & output)
{
  output.reset();
  Status status = validate_pipeline_config(config);
  if (!status.is_ok()) {
    return status;
  }
  ModelStore store(config.models_dir);
  ModelPaths paths;
  status = store.resolve(config.model_directory, config.model_file, paths);
  if (!status.is_ok()) {
    return status;
  }

  std::unique_ptr<Runtime> runtime;
  status = Runtime::create(runtime);
  if (!status.is_ok()) {
    return status;
  }

  std::unique_ptr<Session> session;
  CompileProfile profile;
  profile.device = config.device;
  profile.model_precision = config.model_precision;
  profile.cache_dir = config.openvino_cache_dir;
  profile.request_count = config.request_count;
  profile.allow_cpu_fallback = config.allow_cpu_fallback;
  std::string selected_device;
  status = runtime->compile_session(paths.xml, profile, session, &selected_device);
  if (!status.is_ok()) {
    return status;
  }

  status = validate_input_shape(session->input_shape(), config);
  if (!status.is_ok()) {
    return status;
  }

  output.reset(new Yolo26Pipeline(config, paths, selected_device, std::move(session)));
  return Status::ok();
}

const PipelineConfig & Yolo26Pipeline::config() const { return config_; }

const ModelPaths & Yolo26Pipeline::model_paths() const { return model_paths_; }

const std::string & Yolo26Pipeline::selected_device() const { return selected_device_; }

Status Yolo26Pipeline::infer(const cv::Mat & rgb_image, InferenceResult & output)
{
  output = InferenceResult();
  if (config_.batch != 1) {
    return Status::error(
      StatusCode::kInvalidArgument, "single-image inference requires a batch-one model");
  }

  BatchInferenceResult batch_output;
  const Status status = infer_batch({rgb_image}, batch_output);
  if (!status.is_ok()) {
    return status;
  }
  if (batch_output.results.size() != 1U) {
    return Status::error(
      StatusCode::kInternalError, "batch-one inference did not return one result");
  }
  output = std::move(batch_output.results[0]);
  output.outputs = std::move(batch_output.outputs);
  output.timings = batch_output.timings;
  return Status::ok();
}

Status Yolo26Pipeline::infer_batch(
  const std::vector<cv::Mat> & rgb_images, BatchInferenceResult & output)
{
  output = BatchInferenceResult();
  if (rgb_images.size() != static_cast<std::size_t>(config_.batch)) {
    return Status::error(StatusCode::kInvalidArgument, "image count does not match pipeline batch");
  }

  const std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
  Status status = preprocessor_.prepare_batch(rgb_images, input_buffer_, letterbox_buffer_);
  const std::chrono::steady_clock::time_point end = std::chrono::steady_clock::now();
  output.timings.preprocess_ms = elapsed_ms(start, end);
  if (!status.is_ok()) {
    return status;
  }

  InferenceResult raw_output;
  status = session_->infer(input_buffer_, raw_output);
  output.timings.inference_ms = raw_output.timings.inference_ms;
  if (!status.is_ok()) {
    return status;
  }
  output.outputs = std::move(raw_output.outputs);

  return postprocessor_.process(output.outputs, letterbox_buffer_, output.results, output.timings);
}

std::size_t Yolo26Pipeline::request_count() const { return session_->request_count(); }

Status Yolo26Pipeline::start_async(const std::size_t slot, const cv::Mat & rgb_image)
{
  if (config_.batch != 1) {
    return Status::error(
      StatusCode::kInvalidArgument, "asynchronous inference requires a batch-one model");
  }
  if (slot >= async_slots_.size() || async_slots_[slot].active) {
    return Status::error(StatusCode::kInvalidArgument, "asynchronous pipeline slot is unavailable");
  }

  std::vector<float> * input = nullptr;
  Status status = session_->acquire_async_input(slot, input);
  if (!status.is_ok()) {
    return status;
  }
  AsyncSlot & async_slot = async_slots_[slot];
  async_slot.letterboxes.resize(1U);
  const std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
  status = preprocessor_.prepare(rgb_image, *input, async_slot.letterboxes[0]);
  const std::chrono::steady_clock::time_point end = std::chrono::steady_clock::now();
  async_slot.preprocess_ms = elapsed_ms(start, end);
  if (!status.is_ok()) {
    (void)session_->cancel_async_input(slot);
    return status;
  }
  status = session_->start_async(slot);
  if (!status.is_ok()) {
    async_slot.letterboxes.clear();
    return status;
  }
  async_slot.active = true;
  return Status::ok();
}

Status Yolo26Pipeline::async_ready(const std::size_t slot, bool & ready)
{
  ready = false;
  if (slot >= async_slots_.size() || !async_slots_[slot].active) {
    return Status::error(StatusCode::kInvalidArgument, "asynchronous pipeline slot is not active");
  }
  return session_->async_ready(slot, ready);
}

Status Yolo26Pipeline::wait_async(const std::size_t slot, InferenceResult & output)
{
  output = InferenceResult();
  if (slot >= async_slots_.size() || !async_slots_[slot].active) {
    return Status::error(StatusCode::kInvalidArgument, "asynchronous pipeline slot is not active");
  }

  AsyncSlot & async_slot = async_slots_[slot];
  Status status = session_->wait_async(slot, output);
  async_slot.active = false;
  output.timings.preprocess_ms = async_slot.preprocess_ms;
  if (!status.is_ok()) {
    async_slot.letterboxes.clear();
    return status;
  }
  std::vector<InferenceResult> results;
  StageTimings timings = output.timings;
  status = postprocessor_.process(output.outputs, async_slot.letterboxes, results, timings);
  async_slot.letterboxes.clear();
  if (!status.is_ok()) {
    return status;
  }
  if (results.size() != 1U) {
    return Status::error(
      StatusCode::kInternalError,
      "asynchronous batch-one inference returned an invalid result count");
  }
  std::vector<RawTensor> raw_outputs = std::move(output.outputs);
  output = std::move(results[0]);
  output.outputs = std::move(raw_outputs);
  output.timings = timings;
  return status;
}

Status Yolo26Pipeline::drain_async()
{
  const Status status = session_->drain_async();
  for (AsyncSlot & slot : async_slots_) {
    slot.active = false;
    slot.letterboxes.clear();
    slot.preprocess_ms = 0.0;
  }
  return status;
}

}  // namespace semantic_vision
