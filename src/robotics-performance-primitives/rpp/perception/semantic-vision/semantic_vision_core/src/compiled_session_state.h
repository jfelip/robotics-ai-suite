// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__COMPILED_SESSION_STATE_H_
#define SEMANTIC_VISION_CORE__COMPILED_SESSION_STATE_H_

#include <chrono>
#include <cstddef>
#include <openvino/openvino.hpp>
#include <utility>
#include <vector>

namespace semantic_vision
{
namespace detail
{

enum class InferRequestState
{
  kAvailable = 0,
  kPreparing,
  kRunning
};

class CompiledSessionState final
{
public:
  CompiledSessionState(ov::CompiledModel compiled_model, const std::size_t request_count)
  : model(std::move(compiled_model))
  {
    const ov::Shape shape = model.input().get_shape();
    input_shape.assign(shape.begin(), shape.end());
    requests.reserve(request_count);
    for (std::size_t index = 0U; index < request_count; ++index) {
      requests.push_back(model.create_infer_request());
    }
    input_buffers.resize(request_count);
    request_states.assign(request_count, InferRequestState::kAvailable);
    request_started.resize(request_count);
  }

  ov::CompiledModel model;
  std::vector<ov::InferRequest> requests;
  std::vector<std::vector<float>> input_buffers;
  std::vector<InferRequestState> request_states;
  std::vector<std::chrono::steady_clock::time_point> request_started;
  std::vector<std::size_t> input_shape;
};

}  // namespace detail
}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__COMPILED_SESSION_STATE_H_
