// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__DEVICE_INFO_H_
#define SEMANTIC_VISION_CORE__DEVICE_INFO_H_

#include <cstddef>
#include <string>
#include <vector>

namespace semantic_vision
{

struct DeviceInfo
{
  std::string id;
  std::string full_name;
  std::string architecture;
  std::vector<std::string> capabilities;
};

struct CompileProfile
{
  std::string device = "CPU";
  std::string model_precision = "fp16";
  std::string cache_dir;
  std::size_t request_count = 1U;
  bool allow_cpu_fallback = false;
};

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__DEVICE_INFO_H_
