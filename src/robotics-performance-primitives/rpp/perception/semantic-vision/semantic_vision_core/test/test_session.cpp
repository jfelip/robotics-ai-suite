// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include "model_test_support.h"
#include "semantic_vision_core/runtime.h"
#include "semantic_vision_core/session.h"

namespace
{

std::size_t element_count(const std::vector<std::size_t> & shape)
{
  std::size_t count = 1U;
  for (const std::size_t dimension : shape) {
    count *= dimension;
  }
  return count;
}

void expect_same_outputs(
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

std::unique_ptr<semantic_vision::Session> make_two_request_session(const std::string & device)
{
  std::unique_ptr<semantic_vision::Runtime> runtime;
  semantic_vision::Status status = semantic_vision::Runtime::create(runtime);
  EXPECT_TRUE(status.is_ok()) << status.message();
  if (!status.is_ok()) {
    return nullptr;
  }

  semantic_vision::CompileProfile profile;
  profile.device = device;
  profile.model_precision = "fp16";
  profile.request_count = 2U;
  const std::string model_xml =
    semantic_vision_test::resolve_models_dir(SEMANTIC_VISION_TEST_MODELS_DIR) +
    "/yolo26n-seg-fp16/yolo26n-seg.xml";
  std::unique_ptr<semantic_vision::Session> session;
  status = runtime->compile_session(model_xml, profile, session);
  EXPECT_TRUE(status.is_ok()) << status.message();
  return session;
}

}  // namespace

TEST(SessionTest, RunsTwoOwnedRequestsAndPreservesEachInput)
{
  SKIP_WITHOUT_MODELS(SEMANTIC_VISION_TEST_MODELS_DIR);
  std::unique_ptr<semantic_vision::Session> session = make_two_request_session("CPU");
  ASSERT_NE(session, nullptr);
  ASSERT_EQ(session->request_count(), 2U);

  const std::size_t count = element_count(session->input_shape());
  const std::vector<float> first_input(count, 0.125F);
  const std::vector<float> second_input(count, 0.875F);
  semantic_vision::InferenceResult first_expected;
  semantic_vision::InferenceResult second_expected;
  ASSERT_TRUE(session->infer(first_input, first_expected).is_ok());
  ASSERT_TRUE(session->infer(second_input, second_expected).is_ok());

  std::vector<float> * first_buffer = nullptr;
  std::vector<float> * second_buffer = nullptr;
  ASSERT_TRUE(session->acquire_async_input(0U, first_buffer).is_ok());
  ASSERT_TRUE(session->acquire_async_input(1U, second_buffer).is_ok());
  ASSERT_NE(first_buffer, nullptr);
  ASSERT_NE(second_buffer, nullptr);
  std::copy(first_input.begin(), first_input.end(), first_buffer->begin());
  std::copy(second_input.begin(), second_input.end(), second_buffer->begin());
  ASSERT_TRUE(session->start_async(0U).is_ok());
  ASSERT_TRUE(session->start_async(1U).is_ok());
  bool ready = false;
  EXPECT_TRUE(session->async_ready(0U, ready).is_ok());

  std::vector<float> * unavailable = nullptr;
  EXPECT_FALSE(session->acquire_async_input(0U, unavailable).is_ok());
  EXPECT_EQ(unavailable, nullptr);
  semantic_vision::InferenceResult blocked_sync;
  EXPECT_FALSE(session->infer(first_input, blocked_sync).is_ok());

  semantic_vision::InferenceResult second_actual;
  semantic_vision::InferenceResult first_actual;
  ASSERT_TRUE(session->wait_async(1U, second_actual).is_ok());
  ASSERT_TRUE(session->wait_async(0U, first_actual).is_ok());
  EXPECT_GT(first_actual.timings.inference_ms, 0.0);
  EXPECT_GT(second_actual.timings.inference_ms, 0.0);
  expect_same_outputs(first_expected, first_actual);
  expect_same_outputs(second_expected, second_actual);
}

TEST(SessionTest, DrainsRunningRequestsAndCancelsPreparedInputs)
{
  SKIP_WITHOUT_MODELS(SEMANTIC_VISION_TEST_MODELS_DIR);
  std::unique_ptr<semantic_vision::Session> session = make_two_request_session("CPU");
  ASSERT_NE(session, nullptr);

  std::vector<float> * first_buffer = nullptr;
  std::vector<float> * second_buffer = nullptr;
  ASSERT_TRUE(session->acquire_async_input(0U, first_buffer).is_ok());
  ASSERT_TRUE(session->acquire_async_input(1U, second_buffer).is_ok());
  std::fill(first_buffer->begin(), first_buffer->end(), 0.25F);
  std::fill(second_buffer->begin(), second_buffer->end(), 0.75F);
  ASSERT_TRUE(session->start_async(0U).is_ok());
  ASSERT_TRUE(session->start_async(1U).is_ok());
  ASSERT_TRUE(session->drain_async().is_ok());

  ASSERT_TRUE(session->acquire_async_input(0U, first_buffer).is_ok());
  ASSERT_TRUE(session->acquire_async_input(1U, second_buffer).is_ok());
  EXPECT_TRUE(session->cancel_async_input(0U).is_ok());
  EXPECT_TRUE(session->cancel_async_input(1U).is_ok());
  EXPECT_FALSE(session->cancel_async_input(1U).is_ok());
  EXPECT_TRUE(session->drain_async().is_ok());
}

TEST(SessionTest, RejectsInvalidSlotAndMalformedPreparedInput)
{
  SKIP_WITHOUT_MODELS(SEMANTIC_VISION_TEST_MODELS_DIR);
  std::unique_ptr<semantic_vision::Session> session = make_two_request_session("CPU");
  ASSERT_NE(session, nullptr);

  std::vector<float> * input = nullptr;
  EXPECT_FALSE(session->acquire_async_input(2U, input).is_ok());
  ASSERT_TRUE(session->acquire_async_input(0U, input).is_ok());
  ASSERT_NE(input, nullptr);
  input->pop_back();
  EXPECT_FALSE(session->start_async(0U).is_ok());

  ASSERT_TRUE(session->acquire_async_input(0U, input).is_ok());
  EXPECT_TRUE(session->cancel_async_input(0U).is_ok());
  semantic_vision::InferenceResult output;
  EXPECT_FALSE(session->wait_async(0U, output).is_ok());
}

TEST(SessionTest, RunsTwoOwnedRequestsOnGpuWhenAvailable)
{
  SKIP_WITHOUT_MODELS(SEMANTIC_VISION_TEST_MODELS_DIR);
  std::unique_ptr<semantic_vision::Runtime> runtime;
  semantic_vision::Status status = semantic_vision::Runtime::create(runtime);
  ASSERT_TRUE(status.is_ok()) << status.message();
  std::vector<std::string> devices;
  ASSERT_TRUE(runtime->available_devices(devices).is_ok());
  const auto gpu = std::find_if(devices.begin(), devices.end(), [](const std::string & device) {
    return device.rfind("GPU", 0U) == 0U;
  });
  if (gpu == devices.end()) {
    std::string available;
    for (const std::string & device : devices) {
      available += available.empty() ? device : "," + device;
    }
    GTEST_SKIP() << "GPU is not available; devices=" << available;
  }

  std::unique_ptr<semantic_vision::Session> session = make_two_request_session(*gpu);
  ASSERT_NE(session, nullptr);
  const std::size_t count = element_count(session->input_shape());
  const std::vector<float> first_input(count, 0.375F);
  const std::vector<float> second_input(count, 0.625F);
  semantic_vision::InferenceResult first_expected;
  semantic_vision::InferenceResult second_expected;
  const std::chrono::steady_clock::time_point sequential_start = std::chrono::steady_clock::now();
  ASSERT_TRUE(session->infer(first_input, first_expected).is_ok());
  ASSERT_TRUE(session->infer(second_input, second_expected).is_ok());
  const std::chrono::steady_clock::time_point sequential_end = std::chrono::steady_clock::now();

  std::vector<float> * first_buffer = nullptr;
  std::vector<float> * second_buffer = nullptr;
  ASSERT_TRUE(session->acquire_async_input(0U, first_buffer).is_ok());
  ASSERT_TRUE(session->acquire_async_input(1U, second_buffer).is_ok());
  std::copy(first_input.begin(), first_input.end(), first_buffer->begin());
  std::copy(second_input.begin(), second_input.end(), second_buffer->begin());
  const std::chrono::steady_clock::time_point asynchronous_start = std::chrono::steady_clock::now();
  ASSERT_TRUE(session->start_async(0U).is_ok());
  ASSERT_TRUE(session->start_async(1U).is_ok());

  semantic_vision::InferenceResult first_actual;
  semantic_vision::InferenceResult second_actual;
  ASSERT_TRUE(session->wait_async(0U, first_actual).is_ok());
  ASSERT_TRUE(session->wait_async(1U, second_actual).is_ok());
  const std::chrono::steady_clock::time_point asynchronous_end = std::chrono::steady_clock::now();
  expect_same_outputs(first_expected, first_actual);
  expect_same_outputs(second_expected, second_actual);
  const double sequential_pair_ms =
    std::chrono::duration<double, std::milli>(sequential_end - sequential_start).count();
  const double asynchronous_pair_ms =
    std::chrono::duration<double, std::milli>(asynchronous_end - asynchronous_start).count();
  RecordProperty("sequential_pair_ms", sequential_pair_ms);
  RecordProperty("asynchronous_pair_ms", asynchronous_pair_ms);
}
