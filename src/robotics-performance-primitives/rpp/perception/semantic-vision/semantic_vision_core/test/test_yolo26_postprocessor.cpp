// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <algorithm>
#include <opencv2/core.hpp>
#include <vector>

#include "semantic_vision_core/yolo26_postprocessor.h"

namespace
{

semantic_vision::RawTensor make_detections(std::size_t batch, int tensor_size)
{
  semantic_vision::RawTensor tensor;
  tensor.name = "detections";
  tensor.shape = {batch, 300U, 38U};
  tensor.data.assign(batch * 300U * 38U, 0.0F);
  for (std::size_t index = 0U; index < batch; ++index) {
    float * row = tensor.data.data() + index * 300U * 38U;
    row[0] = static_cast<float>(tensor_size) * 0.25F;
    row[1] = static_cast<float>(tensor_size) * 0.25F;
    row[2] = static_cast<float>(tensor_size) * 0.75F;
    row[3] = static_cast<float>(tensor_size) * 0.75F;
    row[4] = 0.9F;
    row[5] = static_cast<float>(index);
    row[6] = 1.0F;
  }
  return tensor;
}

void set_detection(
  semantic_vision::RawTensor & tensor, std::size_t row_index, float confidence, int raw_class_id,
  float x_offset)
{
  float * row = tensor.data.data() + row_index * 38U;
  row[0] = 100.0F + x_offset;
  row[1] = 100.0F;
  row[2] = 300.0F + x_offset;
  row[3] = 300.0F;
  row[4] = confidence;
  row[5] = static_cast<float>(raw_class_id);
}

semantic_vision::RawTensor make_prototypes(std::size_t batch, int tensor_size)
{
  const std::size_t side = static_cast<std::size_t>(tensor_size / 4);
  const std::size_t plane = side * side;
  const std::size_t image_elements = 32U * plane;
  semantic_vision::RawTensor tensor;
  tensor.name = "prototypes";
  tensor.shape = {batch, 32U, side, side};
  tensor.data.assign(batch * image_elements, 0.0F);
  for (std::size_t index = 0U; index < batch; ++index) {
    const std::size_t begin = index * image_elements;
    std::fill(
      tensor.data.begin() + static_cast<std::ptrdiff_t>(begin),
      tensor.data.begin() + static_cast<std::ptrdiff_t>(begin + plane), 1.0F);
  }
  return tensor;
}

std::vector<semantic_vision::LetterboxInfo> make_letterboxes(std::size_t batch, int tensor_size)
{
  std::vector<semantic_vision::LetterboxInfo> letterboxes(batch);
  for (semantic_vision::LetterboxInfo & letterbox : letterboxes) {
    letterbox.source_width = 64;
    letterbox.source_height = 64;
    letterbox.model_width = tensor_size;
    letterbox.model_height = tensor_size;
    letterbox.resized_width = tensor_size;
    letterbox.resized_height = tensor_size;
    letterbox.scale = static_cast<float>(tensor_size) / 64.0F;
  }
  return letterboxes;
}

}  // namespace

TEST(Yolo26PostprocessorTest, RestoresEveryImageForAllPlannedBatchesAndSizes)
{
  const int tensor_sizes[] = {320, 640, 1280};
  for (int tensor_size : tensor_sizes) {
    for (std::size_t batch = 1U; batch <= 4U; ++batch) {
      semantic_vision::PipelineConfig config;
      config.batch = static_cast<int>(batch);
      config.input_width = tensor_size;
      config.input_height = tensor_size;
      config.output_mode = semantic_vision::OutputMode::kInstances;
      const semantic_vision::Yolo26Postprocessor postprocessor(config);
      const std::vector<semantic_vision::RawTensor> outputs = {
        make_detections(batch, tensor_size), make_prototypes(batch, tensor_size)};
      const std::vector<semantic_vision::LetterboxInfo> letterboxes =
        make_letterboxes(batch, tensor_size);
      std::vector<semantic_vision::InferenceResult> results;
      semantic_vision::StageTimings timings;

      const semantic_vision::Status status =
        postprocessor.process(outputs, letterboxes, results, timings);

      ASSERT_TRUE(status.is_ok()) << "batch=" << batch << " tensor=" << tensor_size
                                  << " error=" << status.message();
      ASSERT_EQ(results.size(), batch);
      for (std::size_t index = 0U; index < batch; ++index) {
        ASSERT_EQ(results[index].candidates.size(), 1U);
        EXPECT_EQ(results[index].candidates[0].class_id, static_cast<int>(index));
        ASSERT_EQ(results[index].instances.size(), 1U);
        EXPECT_EQ(results[index].instances[0].roi_x, 16);
        EXPECT_EQ(results[index].instances[0].roi_y, 16);
        EXPECT_EQ(results[index].instances[0].roi_mask.cols, 32);
        EXPECT_EQ(results[index].instances[0].roi_mask.rows, 32);
        EXPECT_EQ(
          results[index].instances[0].pre_erosion_roi_mask.size(),
          results[index].instances[0].roi_mask.size());
        EXPECT_EQ(
          cv::countNonZero(
            results[index].instances[0].pre_erosion_roi_mask !=
            results[index].instances[0].roi_mask),
          0);
        EXPECT_GT(cv::countNonZero(results[index].instances[0].roi_mask), 0);
      }
      EXPECT_GT(timings.decode_ms, 0.0);
      EXPECT_GT(timings.mask_ms, 0.0);
      EXPECT_GT(timings.roi_ms, 0.0);
    }
  }
}

TEST(Yolo26PostprocessorTest, KeepsRawOutputsAtBatchBoundary)
{
  semantic_vision::PipelineConfig config;
  config.batch = 2;
  config.output_mode = semantic_vision::OutputMode::kRaw;
  const semantic_vision::Yolo26Postprocessor postprocessor(config);
  const std::vector<semantic_vision::RawTensor> outputs;
  const std::vector<semantic_vision::LetterboxInfo> letterboxes = make_letterboxes(2U, 640);
  std::vector<semantic_vision::InferenceResult> results;
  semantic_vision::StageTimings timings;

  const semantic_vision::Status status =
    postprocessor.process(outputs, letterboxes, results, timings);

  ASSERT_TRUE(status.is_ok()) << status.message();
  ASSERT_EQ(results.size(), 2U);
  EXPECT_TRUE(results[0].outputs.empty());
  EXPECT_TRUE(results[1].outputs.empty());
}

TEST(Yolo26PostprocessorTest, FiltersClassBeforeMaskDecoding)
{
  semantic_vision::PipelineConfig config;
  config.output_mode = semantic_vision::OutputMode::kInstances;
  config.enabled_classes.assign(80U, false);
  config.enabled_classes[41] = true;
  const semantic_vision::Yolo26Postprocessor postprocessor(config);
  const std::vector<semantic_vision::RawTensor> outputs = {
    make_detections(1U, 640), make_prototypes(1U, 640)};
  const std::vector<semantic_vision::LetterboxInfo> letterboxes = make_letterboxes(1U, 640);
  std::vector<semantic_vision::InferenceResult> results;
  semantic_vision::StageTimings timings;

  const semantic_vision::Status status =
    postprocessor.process(outputs, letterboxes, results, timings);

  ASSERT_TRUE(status.is_ok()) << status.message();
  ASSERT_EQ(results.size(), 1U);
  EXPECT_TRUE(results[0].candidates.empty());
  EXPECT_TRUE(results[0].instances.empty());
  EXPECT_DOUBLE_EQ(results[0].timings.mask_ms, 0.0);
  EXPECT_DOUBLE_EQ(results[0].timings.roi_ms, 0.0);
}

TEST(Yolo26PostprocessorTest, SuppressesByMappedSemanticClass)
{
  semantic_vision::PipelineConfig config;
  config.output_mode = semantic_vision::OutputMode::kCandidates;
  config.class_count = 2;
  config.raw_to_semantic_class_ids = {0, 0, 1};
  config.nms_iou_threshold = 0.5F;
  semantic_vision::RawTensor detections = make_detections(1U, 640);
  set_detection(detections, 0U, 0.95F, 0, 0.0F);
  set_detection(detections, 1U, 0.90F, 1, 2.0F);
  set_detection(detections, 2U, 0.85F, 2, 2.0F);
  const semantic_vision::Yolo26Postprocessor postprocessor(config);
  std::vector<semantic_vision::InferenceResult> results;
  semantic_vision::StageTimings timings;

  const semantic_vision::Status status =
    postprocessor.process({detections}, make_letterboxes(1U, 640), results, timings);

  ASSERT_TRUE(status.is_ok()) << status.message();
  ASSERT_EQ(results.size(), 1U);
  ASSERT_EQ(results[0].candidates.size(), 2U);
  EXPECT_EQ(results[0].candidates[0].raw_class_id, 0);
  EXPECT_EQ(results[0].candidates[0].class_id, 0);
  EXPECT_EQ(results[0].candidates[1].raw_class_id, 2);
  EXPECT_EQ(results[0].candidates[1].class_id, 1);
}
