// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "franka_continuous_gripper/gripper_command_worker.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <stdexcept>
#include <utility>

namespace franka_continuous_gripper {
namespace {

int direction(double value) {
  return value > 0.0 ? 1 : -1;
}

}  // namespace

GripperCommandWorker::GripperCommandWorker(std::shared_ptr<GripperBackend> backend,
                                           GripperCommandWorkerConfig config)
    : backend_(std::move(backend)),
      config_(config),
      max_width_(config.max_width),
      last_refresh_(std::chrono::steady_clock::now()) {
  if (!backend_) {
    throw std::invalid_argument("Gripper backend must not be null");
  }
  if (!std::isfinite(config_.max_width) || config_.max_width <= 0.0) {
    throw std::invalid_argument("max_width must be finite and positive");
  }
  worker_thread_ = std::thread(&GripperCommandWorker::run, this);
}

GripperCommandWorker::~GripperCommandWorker() {
  shutdown();
}

std::optional<GripperCommandWorker::Sequence> GripperCommandWorker::submitPosition(double width) {
  if (!std::isfinite(width)) {
    return std::nullopt;
  }
  return submit(Command{ControlMode::kPosition, std::clamp(width, 0.0, max_width_.load())});
}

std::optional<GripperCommandWorker::Sequence> GripperCommandWorker::submitVelocity(
    double velocity) {
  if (!std::isfinite(velocity)) {
    return std::nullopt;
  }
  const double clamped_velocity = std::clamp(velocity, -config_.max_velocity, config_.max_velocity);
  if (std::abs(clamped_velocity) <= config_.velocity_deadband) {
    return submitStop();
  }
  return submit(Command{ControlMode::kVelocity, clamped_velocity});
}

std::optional<GripperCommandWorker::Sequence> GripperCommandWorker::submitEffort(double effort) {
  if (!std::isfinite(effort)) {
    return std::nullopt;
  }
  if (std::abs(effort) <= config_.effort_deadband) {
    return submitStop();
  }
  const double command = effort > 0.0 ? std::min(effort, config_.max_effort) : -1.0;
  return submit(Command{ControlMode::kEffort, command});
}

GripperCommandWorker::Sequence GripperCommandWorker::submitHoming() {
  return submit(Command{ControlMode::kHoming, 0.0});
}

GripperCommandWorker::Sequence GripperCommandWorker::submitStop() {
  return submit(Command{ControlMode::kStopped, 0.0});
}

GripperCommandWorker::Sequence GripperCommandWorker::submit(Command command) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (shutting_down_) {
    return 0;
  }
  command.sequence = next_sequence_++;
  command.stamp = std::chrono::steady_clock::now();
  desired_command_ = command;
  last_refresh_ = command.stamp;
  condition_.notify_one();
  return command.sequence;
}

bool GripperCommandWorker::waitUntilHandled(Sequence sequence, std::chrono::milliseconds timeout) {
  if (sequence == 0) {
    return false;
  }
  std::unique_lock<std::mutex> lock(mutex_);
  return handled_condition_.wait_for(lock, timeout, [this, sequence]() {
    return state_.handled_sequence >= sequence || shutting_down_;
  });
}

bool GripperCommandWorker::waitUntilComplete(Sequence sequence, std::chrono::milliseconds timeout) {
  if (sequence == 0) {
    return false;
  }
  std::unique_lock<std::mutex> lock(mutex_);
  return completed_condition_.wait_for(lock, timeout, [this, sequence]() {
    return state_.completed_sequence >= sequence || shutting_down_;
  });
}

void GripperCommandWorker::updateMaxWidth(double max_width) {
  if (std::isfinite(max_width) && max_width > 0.0) {
    max_width_.store(max_width);
  }
}

GripperCommandWorkerState GripperCommandWorker::state() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}

void GripperCommandWorker::shutdown() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (shutting_down_) {
      return;
    }
    shutting_down_ = true;
  }
  condition_.notify_all();
  handled_condition_.notify_all();
  completed_condition_.notify_all();
  if (worker_thread_.joinable()) {
    worker_thread_.join();
  }
}

void GripperCommandWorker::run() {
  while (true) {
    std::optional<Command> command;
    bool watchdog_expired = false;
    bool reap_operation = false;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      const auto wake_predicate = [this]() {
        return shutting_down_ || operation_complete_ ||
               (desired_command_ && desired_command_->sequence > state_.handled_sequence);
      };

      if (watchdogEnabled(state_.active_mode)) {
        const auto timeout = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            config_.command_timeout);
        const auto deadline = last_refresh_ + timeout;
        if (!condition_.wait_until(lock, deadline, wake_predicate)) {
          watchdog_expired = true;
        }
      } else {
        condition_.wait(lock, wake_predicate);
      }

      if (shutting_down_) {
        break;
      }
      reap_operation = operation_complete_;
      if (desired_command_ && desired_command_->sequence > state_.handled_sequence) {
        command = desired_command_;
      } else if (watchdog_expired && watchdogEnabled(state_.active_mode)) {
        Command stop_command;
        stop_command.mode = ControlMode::kStopped;
        stop_command.sequence = next_sequence_++;
        stop_command.stamp = std::chrono::steady_clock::now();
        desired_command_ = stop_command;
        command = stop_command;
      }
    }

    if (reap_operation) {
      stopAndJoinOperation(false);
    }
    if (command) {
      processCommand(*command);
    }
  }

  stopAndJoinOperation(true);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    active_command_.reset();
    state_.active_mode = ControlMode::kStopped;
    state_.moving = false;
    state_.commanded_effort = 0.0;
  }
}

bool GripperCommandWorker::shouldSuppress(const Command& command) const {
  if (!active_command_ || active_command_->mode != command.mode) {
    return false;
  }
  switch (command.mode) {
    case ControlMode::kStopped:
      return true;
    case ControlMode::kHoming:
      return false;
    case ControlMode::kPosition:
      return std::abs(command.value - active_command_->value) <= config_.position_tolerance;
    case ControlMode::kVelocity:
      return direction(command.value) == direction(active_command_->value) &&
             std::abs(std::abs(command.value) - std::abs(active_command_->value)) <=
                 config_.velocity_change_threshold;
    case ControlMode::kEffort:
      if (direction(command.value) != direction(active_command_->value)) {
        return false;
      }
      return command.value < 0.0 ||
             std::abs(command.value - active_command_->value) <= config_.effort_change_threshold;
  }
  return false;
}

bool GripperCommandWorker::watchdogEnabled(ControlMode mode) const {
  switch (mode) {
    case ControlMode::kPosition:
      return config_.position_watchdog_enabled;
    case ControlMode::kVelocity:
      return config_.velocity_watchdog_enabled;
    case ControlMode::kEffort:
      return config_.effort_watchdog_enabled;
    case ControlMode::kStopped:
    case ControlMode::kHoming:
      return false;
  }
  return false;
}

void GripperCommandWorker::processCommand(const Command& command) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (shouldSuppress(command)) {
      state_.handled_sequence = command.sequence;
      state_.completed_sequence = command.sequence;
      handled_condition_.notify_all();
      completed_condition_.notify_all();
      return;
    }
  }

  if (command.mode == ControlMode::kStopped) {
    const bool stop_succeeded = stopAndJoinOperation(true);
    std::lock_guard<std::mutex> lock(mutex_);
    active_command_ = command;
    state_.active_mode = ControlMode::kStopped;
    state_.moving = false;
    state_.commanded_effort = 0.0;
    state_.handled_sequence = command.sequence;
    state_.completed_sequence = command.sequence;
    state_.last_operation_succeeded = stop_succeeded;
    handled_condition_.notify_all();
    completed_condition_.notify_all();
    return;
  }

  bool has_active_command = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    has_active_command = active_command_.has_value();
  }
  if (has_active_command) {
    stopAndJoinOperation(true);
  } else {
    stopAndJoinOperation(false);
  }
  startOperation(command);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    state_.handled_sequence = command.sequence;
    handled_condition_.notify_all();
  }
}

void GripperCommandWorker::startOperation(const Command& command) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    active_command_ = command;
    operation_complete_ = false;
    operation_succeeded_ = true;
    operation_error_.clear();
    state_.active_mode = command.mode;
    state_.moving = true;
    state_.commanded_effort =
        command.mode == ControlMode::kEffort && command.value > 0.0 ? command.value : 0.0;
  }

  operation_thread_ = std::thread([this, command]() {
    bool success = false;
    std::string error;
    try {
      switch (command.mode) {
        case ControlMode::kPosition:
          success = backend_->move(command.value, config_.position_speed);
          break;
        case ControlMode::kVelocity:
          success = backend_->move(command.value > 0.0 ? max_width_.load() : 0.0,
                                   std::abs(command.value));
          break;
        case ControlMode::kEffort:
          if (command.value > 0.0) {
            success = backend_->grasp(config_.effort_grasp_width, config_.effort_grasp_speed,
                                      command.value, config_.epsilon_inner, config_.epsilon_outer);
          } else {
            success = backend_->move(max_width_.load(), config_.effort_release_speed);
          }
          break;
        case ControlMode::kHoming:
          success = backend_->homing();
          break;
        case ControlMode::kStopped:
          break;
      }
    } catch (const std::exception& exception) {
      error = exception.what();
    } catch (...) {
      error = "Unknown gripper backend exception";
    }

    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!success && error.empty()) {
        error = "Gripper operation returned false";
      }
      operation_succeeded_ = success;
      operation_error_ = error;
      operation_complete_ = true;
      state_.moving = false;
      state_.completed_sequence = command.sequence;
      state_.last_operation_succeeded = success && error.empty();
      if (!error.empty()) {
        state_.last_error = error;
      }
    }
    condition_.notify_one();
    completed_condition_.notify_all();
  });
}

bool GripperCommandWorker::stopAndJoinOperation(bool call_stop) {
  bool moving = false;
  bool has_active_command = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    moving = state_.moving;
    has_active_command = active_command_.has_value();
  }
  bool stop_succeeded = true;
  if (call_stop && (moving || has_active_command)) {
    stop_succeeded = callStop();
  }
  if (operation_thread_.joinable()) {
    operation_thread_.join();
  }

  std::lock_guard<std::mutex> lock(mutex_);
  if (!operation_succeeded_ && operation_error_.empty()) {
    operation_error_ = "Gripper operation returned false";
  }
  if (!operation_error_.empty()) {
    state_.last_error = operation_error_;
  }
  operation_complete_ = false;
  state_.moving = false;
  return stop_succeeded;
}

bool GripperCommandWorker::callStop() {
  try {
    if (!backend_->stop()) {
      recordError("Gripper stop returned false");
      return false;
    }
    return true;
  } catch (const std::exception& exception) {
    recordError(exception.what());
  } catch (...) {
    recordError("Unknown gripper stop exception");
  }
  return false;
}

void GripperCommandWorker::recordError(const std::string& error) {
  std::lock_guard<std::mutex> lock(mutex_);
  state_.last_error = error;
}

}  // namespace franka_continuous_gripper