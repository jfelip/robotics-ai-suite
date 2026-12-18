// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_core/session.h"

#include <chrono>
#include <exception>
#include <openvino/openvino.hpp>
#include <string>
#include <utility>

#include "compiled_session_state.h"
#include "semantic_vision_core/time_utils.h"

namespace semantic_vision
{
namespace
{

std::size_t shape_size(const std::vector<std::size_t> & shape)
{
  std::size_t size = 1U;
  for (std::size_t dimension : shape) {
    size *= dimension;
  }
  return size;
}

bool all_requests_available(const detail::CompiledSessionState & state)
{
  for (const detail::InferRequestState request_state : state.request_states) {
    if (request_state != detail::InferRequestState::kAvailable) {
      return false;
    }
  }
  return true;
}

Status copy_outputs(
  const detail::CompiledSessionState & state, ov::InferRequest & request, InferenceResult & output)
{
  const std::size_t output_count = state.model.outputs().size();
  output.outputs.reserve(output_count);
  for (std::size_t index = 0U; index < output_count; ++index) {
    const ov::Tensor tensor = request.get_output_tensor(index);
    if (tensor.get_element_type() != ov::element::f32) {
      return Status::error(
        StatusCode::kOpenVinoError, "minimal session requires f32 model outputs");
    }

    RawTensor raw;
    const auto names = state.model.output(index).get_names();
    raw.name = names.empty() ? "output_" + std::to_string(index) : *names.begin();
    const ov::Shape output_shape = tensor.get_shape();
    raw.shape.assign(output_shape.begin(), output_shape.end());

    const float * begin = tensor.data<const float>();
    raw.data.assign(begin, begin + tensor.get_size());
    output.outputs.push_back(std::move(raw));
  }
  return Status::ok();
}

}  // namespace

Session::Session(std::unique_ptr<detail::CompiledSessionState> state) : state_(std::move(state)) {}

Session::~Session() { (void)drain_async(); }

const std::vector<std::size_t> & Session::input_shape() const { return state_->input_shape; }

Status Session::infer(const std::vector<float> & input, InferenceResult & output)
{
  output = InferenceResult();

  if (input.size() != shape_size(state_->input_shape)) {
    return Status::error(
      StatusCode::kInvalidArgument, "input element count does not match the model input shape");
  }
  if (!all_requests_available(*state_)) {
    return Status::error(
      StatusCode::kInvalidArgument, "synchronous inference requires all requests to be available");
  }

  try {
    const ov::Shape shape(state_->input_shape.begin(), state_->input_shape.end());
    ov::Tensor input_tensor(ov::element::f32, shape, const_cast<float *>(input.data()));
    ov::InferRequest & request = state_->requests[0];
    request.set_input_tensor(input_tensor);

    const std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
    request.infer();
    const std::chrono::steady_clock::time_point end = std::chrono::steady_clock::now();
    output.timings.inference_ms = elapsed_ms(start, end);

    const Status copy_status = copy_outputs(*state_, request, output);
    if (!copy_status.is_ok()) {
      output.outputs.clear();
      return copy_status;
    }
  } catch (const std::exception & error) {
    output.outputs.clear();
    return Status::error(StatusCode::kOpenVinoError, error.what());
  }

  return Status::ok();
}

std::size_t Session::request_count() const { return state_->requests.size(); }

Status Session::acquire_async_input(const std::size_t slot, std::vector<float> *& input)
{
  input = nullptr;
  if (slot >= state_->requests.size()) {
    return Status::error(StatusCode::kInvalidArgument, "asynchronous request slot is out of range");
  }
  if (state_->request_states[slot] != detail::InferRequestState::kAvailable) {
    return Status::error(
      StatusCode::kInvalidArgument, "asynchronous request slot is not available");
  }

  std::vector<float> & buffer = state_->input_buffers[slot];
  buffer.resize(shape_size(state_->input_shape));
  state_->request_states[slot] = detail::InferRequestState::kPreparing;
  input = &buffer;
  return Status::ok();
}

Status Session::start_async(const std::size_t slot)
{
  if (slot >= state_->requests.size()) {
    return Status::error(StatusCode::kInvalidArgument, "asynchronous request slot is out of range");
  }
  if (state_->request_states[slot] != detail::InferRequestState::kPreparing) {
    return Status::error(
      StatusCode::kInvalidArgument, "asynchronous request input has not been acquired");
  }

  std::vector<float> & input = state_->input_buffers[slot];
  if (input.size() != shape_size(state_->input_shape)) {
    state_->request_states[slot] = detail::InferRequestState::kAvailable;
    return Status::error(
      StatusCode::kInvalidArgument,
      "asynchronous input element count does not match the model input shape");
  }

  try {
    const ov::Shape shape(state_->input_shape.begin(), state_->input_shape.end());
    ov::Tensor input_tensor(ov::element::f32, shape, input.data());
    state_->requests[slot].set_input_tensor(input_tensor);
    state_->request_started[slot] = std::chrono::steady_clock::now();
    state_->requests[slot].start_async();
    state_->request_states[slot] = detail::InferRequestState::kRunning;
  } catch (const std::exception & error) {
    state_->request_states[slot] = detail::InferRequestState::kAvailable;
    return Status::error(StatusCode::kOpenVinoError, error.what());
  }
  return Status::ok();
}

Status Session::async_ready(const std::size_t slot, bool & ready)
{
  ready = false;
  if (slot >= state_->requests.size()) {
    return Status::error(StatusCode::kInvalidArgument, "asynchronous request slot is out of range");
  }
  if (state_->request_states[slot] != detail::InferRequestState::kRunning) {
    return Status::error(StatusCode::kInvalidArgument, "asynchronous request slot is not running");
  }
  try {
    ready = state_->requests[slot].wait_for(std::chrono::milliseconds(0));
  } catch (const std::exception & error) {
    return Status::error(StatusCode::kOpenVinoError, error.what());
  }
  return Status::ok();
}

Status Session::cancel_async_input(const std::size_t slot)
{
  if (slot >= state_->requests.size()) {
    return Status::error(StatusCode::kInvalidArgument, "asynchronous request slot is out of range");
  }
  if (state_->request_states[slot] != detail::InferRequestState::kPreparing) {
    return Status::error(
      StatusCode::kInvalidArgument, "asynchronous request slot is not preparing input");
  }
  state_->request_states[slot] = detail::InferRequestState::kAvailable;
  return Status::ok();
}

Status Session::wait_async(const std::size_t slot, InferenceResult & output)
{
  output = InferenceResult();
  if (slot >= state_->requests.size()) {
    return Status::error(StatusCode::kInvalidArgument, "asynchronous request slot is out of range");
  }
  if (state_->request_states[slot] != detail::InferRequestState::kRunning) {
    return Status::error(StatusCode::kInvalidArgument, "asynchronous request slot is not running");
  }

  try {
    state_->requests[slot].wait();
    const std::chrono::steady_clock::time_point end = std::chrono::steady_clock::now();
    output.timings.inference_ms = elapsed_ms(state_->request_started[slot], end);
    const Status copy_status = copy_outputs(*state_, state_->requests[slot], output);
    state_->request_states[slot] = detail::InferRequestState::kAvailable;
    if (!copy_status.is_ok()) {
      output.outputs.clear();
      return copy_status;
    }
  } catch (const std::exception & error) {
    state_->request_states[slot] = detail::InferRequestState::kAvailable;
    output.outputs.clear();
    return Status::error(StatusCode::kOpenVinoError, error.what());
  }
  return Status::ok();
}

Status Session::drain_async()
{
  Status result = Status::ok();
  for (std::size_t slot = 0U; slot < state_->requests.size(); ++slot) {
    if (state_->request_states[slot] == detail::InferRequestState::kPreparing) {
      state_->request_states[slot] = detail::InferRequestState::kAvailable;
      continue;
    }
    if (state_->request_states[slot] != detail::InferRequestState::kRunning) {
      continue;
    }
    InferenceResult output;
    const Status status = wait_async(slot, output);
    if (!status.is_ok() && result.is_ok()) {
      result = status;
    }
  }
  return result;
}

}  // namespace semantic_vision
