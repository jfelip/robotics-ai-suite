// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <algorithm>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "semantic_vision_core/runtime.h"
#include "semantic_vision_core/session.h"

TEST(RuntimeTest, ReportsCpuDevice)
{
  std::unique_ptr<semantic_vision::Runtime> runtime;
  semantic_vision::Status status = semantic_vision::Runtime::create(runtime);
  ASSERT_TRUE(status.is_ok()) << status.message();
  ASSERT_NE(runtime, nullptr);

  std::vector<std::string> devices;
  status = runtime->available_devices(devices);
  ASSERT_TRUE(status.is_ok()) << status.message();
  EXPECT_NE(std::find(devices.begin(), devices.end(), "CPU"), devices.end());
}

TEST(RuntimeTest, RejectsEmptyCompileArguments)
{
  std::unique_ptr<semantic_vision::Runtime> runtime;
  semantic_vision::Status status = semantic_vision::Runtime::create(runtime);
  ASSERT_TRUE(status.is_ok()) << status.message();

  std::unique_ptr<semantic_vision::Session> session;
  semantic_vision::CompileProfile profile;
  status = runtime->compile_session("", profile, session);
  EXPECT_FALSE(status.is_ok());
  EXPECT_EQ(status.code(), semantic_vision::StatusCode::kInvalidArgument);
}

TEST(RuntimeTest, ReportsPlainDeviceCapabilities)
{
  std::unique_ptr<semantic_vision::Runtime> runtime;
  semantic_vision::Status status = semantic_vision::Runtime::create(runtime);
  ASSERT_TRUE(status.is_ok()) << status.message();

  std::vector<semantic_vision::DeviceInfo> devices;
  status = runtime->device_inventory(devices);
  ASSERT_TRUE(status.is_ok()) << status.message();

  const auto cpu = std::find_if(
    devices.begin(), devices.end(),
    [](const semantic_vision::DeviceInfo & info) { return info.id == "CPU"; });
  ASSERT_NE(cpu, devices.end());
  EXPECT_FALSE(cpu->full_name.empty());
  EXPECT_FALSE(cpu->architecture.empty());
  EXPECT_NE(
    std::find(cpu->capabilities.begin(), cpu->capabilities.end(), "FP32"), cpu->capabilities.end());
}

TEST(RuntimeTest, RejectsUnknownModelPrecision)
{
  std::unique_ptr<semantic_vision::Runtime> runtime;
  semantic_vision::Status status = semantic_vision::Runtime::create(runtime);
  ASSERT_TRUE(status.is_ok()) << status.message();

  semantic_vision::CompileProfile profile;
  profile.model_precision = "bf16";
  std::unique_ptr<semantic_vision::Session> session;
  status = runtime->compile_session("/unused/model.xml", profile, session);

  EXPECT_FALSE(status.is_ok());
  EXPECT_EQ(status.code(), semantic_vision::StatusCode::kInvalidArgument);
  EXPECT_EQ(session, nullptr);
}

TEST(RuntimeTest, RejectsUnsupportedRequestCount)
{
  std::unique_ptr<semantic_vision::Runtime> runtime;
  semantic_vision::Status status = semantic_vision::Runtime::create(runtime);
  ASSERT_TRUE(status.is_ok()) << status.message();

  semantic_vision::CompileProfile profile;
  profile.request_count = 3U;
  std::unique_ptr<semantic_vision::Session> session;
  status = runtime->compile_session("/unused/model.xml", profile, session);

  EXPECT_FALSE(status.is_ok());
  EXPECT_EQ(status.code(), semantic_vision::StatusCode::kInvalidArgument);
  EXPECT_EQ(session, nullptr);
}

TEST(RuntimeTest, FallsBackOnlyWhenEnabledAndReportsCpu)
{
  std::vector<std::string> attempts;
  const semantic_vision::CompileAttempt compile = [&attempts](const std::string & device) {
    attempts.push_back(device);
    if (device == "GPU") {
      throw std::runtime_error("simulated GPU compile failure");
    }
    return semantic_vision::Status::ok();
  };
  std::string selected;

  semantic_vision::Status status =
    semantic_vision::select_compile_device("GPU", false, compile, selected);
  EXPECT_FALSE(status.is_ok());
  EXPECT_TRUE(selected.empty());
  EXPECT_EQ(attempts, (std::vector<std::string>{"GPU"}));
  EXPECT_NE(status.message().find("simulated GPU"), std::string::npos);

  attempts.clear();
  status = semantic_vision::select_compile_device("GPU", true, compile, selected);
  EXPECT_TRUE(status.is_ok()) << status.message();
  EXPECT_EQ(selected, "CPU");
  EXPECT_EQ(attempts, (std::vector<std::string>{"GPU", "CPU"}));
}

TEST(RuntimeTest, PreservesPrimaryErrorWhenCpuFallbackAlsoFails)
{
  const semantic_vision::CompileAttempt compile = [](const std::string & device) {
    return semantic_vision::Status::error(
      semantic_vision::StatusCode::kOpenVinoError, device + " synthetic failure");
  };
  std::string selected;

  const semantic_vision::Status status =
    semantic_vision::select_compile_device("GPU", true, compile, selected);

  EXPECT_FALSE(status.is_ok());
  EXPECT_TRUE(selected.empty());
  EXPECT_NE(status.message().find("GPU synthetic failure"), std::string::npos);
  EXPECT_NE(status.message().find("CPU synthetic failure"), std::string::npos);
}
