// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__RUNTIME_H_
#define SEMANTIC_VISION_CORE__RUNTIME_H_

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "semantic_vision_core/device_info.h"
#include "semantic_vision_core/status.h"

namespace semantic_vision
{

class Session;

using CompileAttempt = std::function<Status(const std::string &)>;

Status select_compile_device(
  const std::string & requested_device, bool allow_cpu_fallback, const CompileAttempt & attempt,
  std::string & selected_device);

class Runtime final
{
public:
  ~Runtime();

  Runtime(const Runtime &) = delete;
  Runtime & operator=(const Runtime &) = delete;

  static Status create(std::unique_ptr<Runtime> & output);

  Status available_devices(std::vector<std::string> & output) const;

  Status device_inventory(std::vector<DeviceInfo> & output) const;

  Status compile_session(
    const std::string & model_xml, const CompileProfile & profile,
    std::unique_ptr<Session> & output, std::string * selected_device = nullptr);

private:
  class Impl;

  Runtime();

  std::unique_ptr<Impl> impl_;
};

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__RUNTIME_H_
