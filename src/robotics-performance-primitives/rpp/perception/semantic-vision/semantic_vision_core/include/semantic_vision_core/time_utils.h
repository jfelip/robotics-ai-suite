// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__TIME_UTILS_H_
#define SEMANTIC_VISION_CORE__TIME_UTILS_H_

#include <chrono>

namespace semantic_vision
{

inline double elapsed_ms(
  const std::chrono::steady_clock::time_point & start,
  const std::chrono::steady_clock::time_point & end)
{
  return std::chrono::duration<double, std::milli>(end - start).count();
}

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__TIME_UTILS_H_
