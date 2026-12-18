// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include "franka_continuous_gripper/gripper_backend.hpp"

namespace franka_continuous_gripper {

enum class ControlMode : std::uint8_t {
  kStopped = 0,
  kPosition = 1,
  kVelocity = 2,
  kEffort = 3,
  kHoming = 4
};

struct GripperCommandWorkerConfig {
  double max_width{0.08};
  double position_speed{0.05};
  double position_tolerance{0.0005};
  double max_velocity{0.10};
  double velocity_deadband{0.001};
  double velocity_change_threshold{0.003};
  double effort_grasp_speed{0.03};
  double effort_release_speed{0.03};
  double effort_grasp_width{0.0};
  double effort_deadband{1.0};
  double effort_change_threshold{1.0};
  double max_effort{40.0};
  double epsilon_inner{0.005};
  double epsilon_outer{0.005};
  std::chrono::duration<double> command_timeout{0.25};
  bool position_watchdog_enabled{false};
  bool velocity_watchdog_enabled{true};
  bool effort_watchdog_enabled{true};
};

struct GripperCommandWorkerState {
  ControlMode active_mode{ControlMode::kStopped};
  bool moving{false};
  double commanded_effort{0.0};
  std::uint64_t handled_sequence{0};
  std::uint64_t completed_sequence{0};
  bool last_operation_succeeded{true};
  std::string last_error;
};

class GripperCommandWorker {
 public:
  using Sequence = std::uint64_t;

  GripperCommandWorker(std::shared_ptr<GripperBackend> backend, GripperCommandWorkerConfig config);
  ~GripperCommandWorker();

  GripperCommandWorker(const GripperCommandWorker&) = delete;
  GripperCommandWorker& operator=(const GripperCommandWorker&) = delete;

  std::optional<Sequence> submitPosition(double width);
  std::optional<Sequence> submitVelocity(double velocity);
  std::optional<Sequence> submitEffort(double effort);
  Sequence submitHoming();
  Sequence submitStop();

  bool waitUntilHandled(Sequence sequence, std::chrono::milliseconds timeout);
  bool waitUntilComplete(Sequence sequence, std::chrono::milliseconds timeout);
  void updateMaxWidth(double max_width);
  GripperCommandWorkerState state() const;
  void shutdown();

 private:
  struct Command {
    Command(ControlMode command_mode = ControlMode::kStopped, double command_value = 0.0)
        : mode(command_mode), value(command_value) {}

    ControlMode mode{ControlMode::kStopped};
    double value{0.0};
    Sequence sequence{0};
    std::chrono::steady_clock::time_point stamp;
  };

  Sequence submit(Command command);
  void run();
  bool shouldSuppress(const Command& command) const;
  bool watchdogEnabled(ControlMode mode) const;
  void processCommand(const Command& command);
  void startOperation(const Command& command);
  bool stopAndJoinOperation(bool call_stop);
  bool callStop();
  void recordError(const std::string& error);

  std::shared_ptr<GripperBackend> backend_;
  GripperCommandWorkerConfig config_;
  std::atomic<double> max_width_;

  mutable std::mutex mutex_;
  std::condition_variable condition_;
  std::condition_variable handled_condition_;
  std::condition_variable completed_condition_;
  std::optional<Command> desired_command_;
  std::optional<Command> active_command_;
  GripperCommandWorkerState state_;
  Sequence next_sequence_{1};
  std::chrono::steady_clock::time_point last_refresh_;
  bool operation_complete_{false};
  bool operation_succeeded_{true};
  std::string operation_error_;
  bool shutting_down_{false};
  std::thread operation_thread_;
  std::thread worker_thread_;
};

}  // namespace franka_continuous_gripper