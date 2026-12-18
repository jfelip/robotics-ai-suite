// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <memory>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <vector>

#include "model_test_support.h"
#include "semantic_vision_core/yolo26_pipeline.h"

namespace
{

bool has_shape(
  const std::vector<semantic_vision::RawTensor> & tensors,
  const std::vector<std::size_t> & expected)
{
  for (const semantic_vision::RawTensor & tensor : tensors) {
    if (tensor.shape == expected) {
      return true;
    }
  }
  return false;
}

void expect_same_raw_outputs(
  const semantic_vision::InferenceResult & expected,
  const semantic_vision::InferenceResult & actual)
{
  ASSERT_EQ(actual.outputs.size(), expected.outputs.size());
  for (std::size_t index = 0U; index < expected.outputs.size(); ++index) {
    EXPECT_EQ(actual.outputs[index].name, expected.outputs[index].name);
    EXPECT_EQ(actual.outputs[index].shape, expected.outputs[index].shape);
    EXPECT_EQ(actual.outputs[index].data, expected.outputs[index].data);
  }
}

}  // namespace

TEST(Yolo26PipelineTest, RunsKnownFp16ModelOnCpu)
{
  SKIP_WITHOUT_MODELS(SEMANTIC_VISION_TEST_MODELS_DIR);
  semantic_vision::PipelineConfig config;
  config.models_dir = semantic_vision_test::resolve_models_dir(SEMANTIC_VISION_TEST_MODELS_DIR);
  config.device = "CPU";
  config.output_mode = semantic_vision::OutputMode::kInstances;

  std::unique_ptr<semantic_vision::Yolo26Pipeline> pipeline;
  semantic_vision::Status status = semantic_vision::Yolo26Pipeline::create(config, pipeline);
  ASSERT_TRUE(status.is_ok()) << status.message();
  ASSERT_NE(pipeline, nullptr);

  cv::Mat image(720, 1280, CV_8UC3, cv::Scalar(32, 32, 32));
  cv::rectangle(image, cv::Rect(320, 120, 420, 500), cv::Scalar(220, 180, 40), -1);
  cv::circle(image, cv::Point(940, 360), 150, cv::Scalar(40, 100, 220), -1);
  semantic_vision::InferenceResult result;
  status = pipeline->infer(image, result);

  ASSERT_TRUE(status.is_ok()) << status.message();
  EXPECT_GT(result.timings.preprocess_ms, 0.0);
  EXPECT_GT(result.timings.inference_ms, 0.0);
  EXPECT_GT(result.timings.decode_ms, 0.0);
  EXPECT_GT(result.timings.coordinate_ms, 0.0);
  EXPECT_GT(result.timings.mask_ms, 0.0);
  EXPECT_GT(result.timings.roi_ms, 0.0);
  EXPECT_EQ(result.outputs.size(), 2U);
  EXPECT_TRUE(has_shape(result.outputs, {1U, 300U, 38U}));
  EXPECT_TRUE(has_shape(result.outputs, {1U, 32U, 160U, 160U}));
  for (const semantic_vision::RawTensor & tensor : result.outputs) {
    EXPECT_FALSE(tensor.data.empty());
  }
  for (const semantic_vision::DetectionCandidate & candidate : result.candidates) {
    EXPECT_GE(candidate.confidence, config.confidence_threshold);
    EXPECT_GE(candidate.class_id, 0);
    EXPECT_LT(candidate.class_id, config.class_count);
    EXPECT_GE(candidate.x2, candidate.x1);
    EXPECT_GE(candidate.y2, candidate.y1);
  }
  ASSERT_FALSE(result.instances.empty());
  for (const semantic_vision::InstanceResult & instance : result.instances) {
    EXPECT_EQ(instance.roi_mask.type(), CV_8UC1);
    EXPECT_FALSE(instance.roi_mask.empty());
    EXPECT_GE(instance.roi_x, 0);
    EXPECT_GE(instance.roi_y, 0);
    EXPECT_LE(instance.roi_x + instance.roi_mask.cols, image.cols);
    EXPECT_LE(instance.roi_y + instance.roi_mask.rows, image.rows);
    EXPECT_GT(cv::countNonZero(instance.roi_mask), 0);
  }
}

TEST(Yolo26PipelineTest, RejectsEmptyImage)
{
  SKIP_WITHOUT_MODELS(SEMANTIC_VISION_TEST_MODELS_DIR);
  semantic_vision::PipelineConfig config;
  config.models_dir = semantic_vision_test::resolve_models_dir(SEMANTIC_VISION_TEST_MODELS_DIR);
  config.device = "CPU";

  std::unique_ptr<semantic_vision::Yolo26Pipeline> pipeline;
  semantic_vision::Status status = semantic_vision::Yolo26Pipeline::create(config, pipeline);
  ASSERT_TRUE(status.is_ok()) << status.message();

  semantic_vision::InferenceResult result;
  status = pipeline->infer(cv::Mat(), result);

  EXPECT_FALSE(status.is_ok());
  EXPECT_EQ(status.code(), semantic_vision::StatusCode::kInvalidArgument);
}

TEST(Yolo26PipelineTest, OverlapsTwoBatchOneRequestsWithoutChangingOutputs)
{
  SKIP_WITHOUT_MODELS(SEMANTIC_VISION_TEST_MODELS_DIR);
  semantic_vision::PipelineConfig config;
  config.models_dir = semantic_vision_test::resolve_models_dir(SEMANTIC_VISION_TEST_MODELS_DIR);
  config.device = "CPU";
  config.output_mode = semantic_vision::OutputMode::kInstances;
  config.request_count = 2U;

  std::unique_ptr<semantic_vision::Yolo26Pipeline> pipeline;
  semantic_vision::Status status = semantic_vision::Yolo26Pipeline::create(config, pipeline);
  ASSERT_TRUE(status.is_ok()) << status.message();
  ASSERT_EQ(pipeline->request_count(), 2U);

  const cv::Mat first_image(720, 1280, CV_8UC3, cv::Scalar(32, 64, 96));
  const cv::Mat second_image(720, 1280, CV_8UC3, cv::Scalar(128, 160, 192));
  semantic_vision::InferenceResult first_expected;
  semantic_vision::InferenceResult second_expected;
  ASSERT_TRUE(pipeline->infer(first_image, first_expected).is_ok());
  ASSERT_TRUE(pipeline->infer(second_image, second_expected).is_ok());

  ASSERT_TRUE(pipeline->start_async(0U, first_image).is_ok());
  ASSERT_TRUE(pipeline->start_async(1U, second_image).is_ok());
  semantic_vision::InferenceResult first_actual;
  semantic_vision::InferenceResult second_actual;
  ASSERT_TRUE(pipeline->wait_async(0U, first_actual).is_ok());
  ASSERT_TRUE(pipeline->wait_async(1U, second_actual).is_ok());

  expect_same_raw_outputs(first_expected, first_actual);
  expect_same_raw_outputs(second_expected, second_actual);
  EXPECT_EQ(first_actual.instances.size(), first_expected.instances.size());
  EXPECT_EQ(second_actual.instances.size(), second_expected.instances.size());
  EXPECT_GT(first_actual.timings.preprocess_ms, 0.0);
  EXPECT_GT(second_actual.timings.preprocess_ms, 0.0);
}

TEST(Yolo26PipelineTest, CreatesDeviceSeparatedPersistentCache)
{
  SKIP_WITHOUT_MODELS(SEMANTIC_VISION_TEST_MODELS_DIR);
  const std::filesystem::path cache_root =
    std::filesystem::temp_directory_path() / "semantic_vision_openvino_pipeline_cache";
  std::filesystem::remove_all(cache_root);
  semantic_vision::PipelineConfig config;
  config.models_dir = semantic_vision_test::resolve_models_dir(SEMANTIC_VISION_TEST_MODELS_DIR);
  config.device = "CPU";
  config.openvino_cache_dir = cache_root.string();

  std::unique_ptr<semantic_vision::Yolo26Pipeline> pipeline;
  const semantic_vision::Status status = semantic_vision::Yolo26Pipeline::create(config, pipeline);

  ASSERT_TRUE(status.is_ok()) << status.message();
  const std::filesystem::path device_cache = cache_root / "CPU";
  EXPECT_TRUE(std::filesystem::is_directory(device_cache));
  EXPECT_NE(
    std::filesystem::directory_iterator(device_cache), std::filesystem::directory_iterator());
  pipeline.reset();
  std::filesystem::remove_all(cache_root);
}

TEST(Yolo26PipelineTest, RejectsCacheRootThatIsAFile)
{
  SKIP_WITHOUT_MODELS(SEMANTIC_VISION_TEST_MODELS_DIR);
  const std::filesystem::path cache_path =
    std::filesystem::temp_directory_path() / "semantic_vision_openvino_cache_file";
  std::filesystem::remove(cache_path);
  {
    std::ofstream stream(cache_path);
    ASSERT_TRUE(stream.is_open());
    stream << "not a directory\n";
  }
  semantic_vision::PipelineConfig config;
  config.models_dir = semantic_vision_test::resolve_models_dir(SEMANTIC_VISION_TEST_MODELS_DIR);
  config.device = "CPU";
  config.openvino_cache_dir = cache_path.string();
  std::unique_ptr<semantic_vision::Yolo26Pipeline> pipeline;

  const semantic_vision::Status status = semantic_vision::Yolo26Pipeline::create(config, pipeline);

  EXPECT_FALSE(status.is_ok());
  EXPECT_EQ(status.code(), semantic_vision::StatusCode::kInvalidArgument);
  EXPECT_EQ(pipeline, nullptr);
  std::filesystem::remove(cache_path);
}

TEST(Yolo26PipelineTest, RejectsInvalidEnabledClassMask)
{
  semantic_vision::PipelineConfig config;
  config.enabled_classes.assign(79U, true);
  std::unique_ptr<semantic_vision::Yolo26Pipeline> pipeline;

  const semantic_vision::Status status = semantic_vision::Yolo26Pipeline::create(config, pipeline);

  EXPECT_FALSE(status.is_ok());
  EXPECT_EQ(status.code(), semantic_vision::StatusCode::kInvalidArgument);
  EXPECT_EQ(pipeline, nullptr);
}
