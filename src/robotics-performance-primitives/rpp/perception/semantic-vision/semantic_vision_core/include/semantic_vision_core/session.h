// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__SESSION_H_
#define SEMANTIC_VISION_CORE__SESSION_H_

#include <memory>
#include <vector>

#include "semantic_vision_core/inference_types.h"
#include "semantic_vision_core/status.h"

namespace semantic_vision
{

namespace detail
{
class CompiledSessionState;
}

class Runtime;

class Session final
{
public:
  ~Session();

  Session(const Session &) = delete;
  Session & operator=(const Session &) = delete;

  const std::vector<std::size_t> & input_shape() const;

  Status infer(const std::vector<float> & input, InferenceResult & output);

  std::size_t request_count() const;

  Status acquire_async_input(std::size_t slot, std::vector<float> *& input);

  Status start_async(std::size_t slot);

  Status async_ready(std::size_t slot, bool & ready);

  Status cancel_async_input(std::size_t slot);

  Status wait_async(std::size_t slot, InferenceResult & output);

  Status drain_async();

private:
  friend class Runtime;

  explicit Session(std::unique_ptr<detail::CompiledSessionState> state);

  std::unique_ptr<detail::CompiledSessionState> state_;
};

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__SESSION_H_
