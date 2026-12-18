// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__YOLO26_PIPELINE_H_
#define SEMANTIC_VISION_CORE__YOLO26_PIPELINE_H_

#include <memory>
#include <opencv2/core/mat.hpp>
#include <vector>

#include "semantic_vision_core/inference_types.h"
#include "semantic_vision_core/model_types.h"
#include "semantic_vision_core/pipeline_config.h"
#include "semantic_vision_core/preprocessor.h"
#include "semantic_vision_core/status.h"
#include "semantic_vision_core/yolo26_postprocessor.h"

namespace semantic_vision
{

class Session;

class Yolo26Pipeline final
{
public:
  ~Yolo26Pipeline();

  Yolo26Pipeline(const Yolo26Pipeline &) = delete;
  Yolo26Pipeline & operator=(const Yolo26Pipeline &) = delete;

  static Status create(const PipelineConfig & config, std::unique_ptr<Yolo26Pipeline> & output);

  const PipelineConfig & config() const;
  const ModelPaths & model_paths() const;
  const std::string & selected_device() const;

  Status infer(const cv::Mat & rgb_image, InferenceResult & output);

  Status infer_batch(const std::vector<cv::Mat> & rgb_images, BatchInferenceResult & output);

  std::size_t request_count() const;

  Status start_async(std::size_t slot, const cv::Mat & rgb_image);

  Status async_ready(std::size_t slot, bool & ready);

  Status wait_async(std::size_t slot, InferenceResult & output);

  Status drain_async();

private:
  struct AsyncSlot
  {
    std::vector<LetterboxInfo> letterboxes;
    double preprocess_ms = 0.0;
    bool active = false;
  };

  Yolo26Pipeline(
    const PipelineConfig & config, const ModelPaths & model_paths,
    const std::string & selected_device, std::unique_ptr<Session> session);

  PipelineConfig config_;
  ModelPaths model_paths_;
  std::string selected_device_;
  Preprocessor preprocessor_;
  std::unique_ptr<Session> session_;
  Yolo26Postprocessor postprocessor_;
  std::vector<float> input_buffer_;
  std::vector<LetterboxInfo> letterbox_buffer_;
  std::vector<AsyncSlot> async_slots_;
};

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__YOLO26_PIPELINE_H_
