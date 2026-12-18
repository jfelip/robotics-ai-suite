// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_core/runtime.h"

#include <algorithm>
#include <cctype>
#include <exception>
#include <filesystem>
#include <openvino/openvino.hpp>
#include <string>
#include <utility>

#include "compiled_session_state.h"
#include "semantic_vision_core/session.h"

namespace semantic_vision
{
namespace
{

std::string cache_component(const std::string & device)
{
  std::string output;
  output.reserve(device.size());
  for (const char character : device) {
    const unsigned char value = static_cast<unsigned char>(character);
    output.push_back(std::isalnum(value) || character == '.' || character == '-' ? character : '_');
  }
  return output.empty() ? "device" : output;
}

Status prepare_cache_directory(const CompileProfile & profile, std::string & output)
{
  output.clear();
  if (profile.cache_dir.empty()) {
    return Status::ok();
  }
  try {
    const std::filesystem::path base(profile.cache_dir);
    if (std::filesystem::exists(base) && !std::filesystem::is_directory(base)) {
      return Status::error(
        StatusCode::kInvalidArgument, "OpenVINO cache path exists and is not a directory");
    }
    const std::filesystem::path device_directory = base / cache_component(profile.device);
    std::filesystem::create_directories(device_directory);
    output = device_directory.string();
  } catch (const std::exception & error) {
    return Status::error(
      StatusCode::kInvalidArgument,
      "cannot prepare OpenVINO cache directory: " + std::string(error.what()));
  }
  return Status::ok();
}

}  // namespace

Status select_compile_device(
  const std::string & requested_device, bool allow_cpu_fallback, const CompileAttempt & attempt,
  std::string & selected_device)
{
  selected_device.clear();
  auto safe_attempt = [&attempt](const std::string & device) {
    try {
      return attempt(device);
    } catch (const std::exception & error) {
      return Status::error(StatusCode::kOpenVinoError, error.what());
    }
  };
  const Status first = safe_attempt(requested_device);
  if (first.is_ok()) {
    selected_device = requested_device;
    return first;
  }
  if (!allow_cpu_fallback || requested_device == "CPU") {
    return Status::error(first.code(), requested_device + " compile failed: " + first.message());
  }
  const Status fallback = safe_attempt("CPU");
  if (fallback.is_ok()) {
    selected_device = "CPU";
    return fallback;
  }
  return Status::error(
    fallback.code(), requested_device + " compile failed: " + first.message() +
                       "; CPU fallback failed: " + fallback.message());
}

class Runtime::Impl
{
public:
  ov::Core core;
};

Runtime::Runtime() : impl_(new Impl()) {}

Runtime::~Runtime() = default;

Status Runtime::create(std::unique_ptr<Runtime> & output)
{
  output.reset();
  try {
    output.reset(new Runtime());
  } catch (const std::exception & error) {
    return Status::error(StatusCode::kOpenVinoError, error.what());
  }
  return Status::ok();
}

Status Runtime::available_devices(std::vector<std::string> & output) const
{
  output.clear();
  try {
    output = impl_->core.get_available_devices();
    std::sort(output.begin(), output.end());
  } catch (const std::exception & error) {
    return Status::error(StatusCode::kOpenVinoError, error.what());
  }
  return Status::ok();
}

Status Runtime::device_inventory(std::vector<DeviceInfo> & output) const
{
  output.clear();
  try {
    std::vector<std::string> devices = impl_->core.get_available_devices();
    std::sort(devices.begin(), devices.end());
    output.reserve(devices.size());
    for (const std::string & id : devices) {
      DeviceInfo info;
      info.id = id;
      info.full_name = impl_->core.get_property(id, ov::device::full_name);
      info.architecture = impl_->core.get_property(id, ov::device::architecture);
      info.capabilities = impl_->core.get_property(id, ov::device::capabilities);
      std::sort(info.capabilities.begin(), info.capabilities.end());
      output.push_back(info);
    }
  } catch (const std::exception & error) {
    output.clear();
    return Status::error(StatusCode::kOpenVinoError, error.what());
  }
  return Status::ok();
}

Status Runtime::compile_session(
  const std::string & model_xml, const CompileProfile & profile, std::unique_ptr<Session> & output,
  std::string * selected_device)
{
  output.reset();
  if (selected_device != nullptr) {
    selected_device->clear();
  }
  if (model_xml.empty()) {
    return Status::error(StatusCode::kInvalidArgument, "model XML path is empty");
  }
  if (profile.device.empty()) {
    return Status::error(StatusCode::kInvalidArgument, "device is empty");
  }
  if (
    profile.model_precision != "fp32" && profile.model_precision != "fp16" &&
    profile.model_precision != "int8") {
    return Status::error(
      StatusCode::kInvalidArgument, "model precision must be one of: fp32, fp16, int8");
  }
  if (profile.request_count < 1U || profile.request_count > 2U) {
    return Status::error(StatusCode::kInvalidArgument, "request count must be one or two");
  }
  std::unique_ptr<Session> compiled;
  const CompileAttempt attempt = [this, &model_xml, &profile,
                                  &compiled](const std::string & device) {
    CompileProfile selected_profile = profile;
    selected_profile.device = device;
    std::string cache_directory;
    const Status cache_status = prepare_cache_directory(selected_profile, cache_directory);
    if (!cache_status.is_ok()) {
      return cache_status;
    }
    try {
      if (!cache_directory.empty()) {
        impl_->core.set_property(ov::cache_dir(cache_directory));
      }
      ov::AnyMap properties;
      properties[ov::hint::performance_mode.name()] = ov::hint::PerformanceMode::LATENCY;
      if (device.rfind("GPU", 0U) == 0U && profile.model_precision == "fp16") {
        properties[ov::hint::inference_precision.name()] = ov::element::f16;
      }

      ov::CompiledModel model = impl_->core.compile_model(model_xml, device, properties);
      if (model.inputs().size() != 1U) {
        return Status::error(
          StatusCode::kOpenVinoError, "minimal session requires exactly one model input");
      }
      if (model.input().get_element_type() != ov::element::f32) {
        return Status::error(
          StatusCode::kOpenVinoError, "minimal session requires an f32 model input");
      }

      std::unique_ptr<detail::CompiledSessionState> state(
        new detail::CompiledSessionState(std::move(model), profile.request_count));
      compiled.reset(new Session(std::move(state)));
      return Status::ok();
    } catch (const std::exception & error) {
      return Status::error(StatusCode::kOpenVinoError, error.what());
    }
  };
  std::string actual_device;
  const Status status =
    select_compile_device(profile.device, profile.allow_cpu_fallback, attempt, actual_device);
  if (!status.is_ok()) {
    return status;
  }
  output = std::move(compiled);
  if (selected_device != nullptr) {
    *selected_device = actual_device;
  }
  return status;
}

}  // namespace semantic_vision
