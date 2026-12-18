// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "policy_execution_guardrails/velocity_shaping_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <thread>
#include <utility>

#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace policy_execution_guardrails {

namespace {

void update_max(std::atomic<std::uint64_t> &value, std::uint64_t candidate) {
  auto current = value.load(std::memory_order_relaxed);
  while (current < candidate &&
         !value.compare_exchange_weak(current, candidate,
                                      std::memory_order_relaxed,
                                      std::memory_order_relaxed)) {
  }
}

std::uint64_t elapsed_ns(std::chrono::steady_clock::time_point start,
                         std::chrono::steady_clock::time_point end) {
  return static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(end - start)
          .count());
}

} // namespace

controller_interface::CallbackReturn VelocityShapingController::on_init() {
  try {
    auto_declare<std::vector<std::string>>("joints", {});
    auto_declare<std::vector<double>>("max_velocity", {});
    auto_declare<std::vector<double>>("max_acceleration", {});
    auto_declare<std::vector<double>>("max_jerk", {});
    auto_declare<double>("control_period_sec", 0.001);
    auto_declare<double>("command_timeout_sec", 0.2);
    auto_declare<double>("stop_timeout_sec", 2.0);
    auto_declare<double>("activation_velocity_tolerance", 0.01);
    auto_declare<double>("stopped_velocity_tolerance", 1e-9);
    auto_declare<double>("stopped_acceleration_tolerance", 1e-6);
    auto_declare<double>("update_period_tolerance_sec", 0.0005);
    auto_declare<double>("max_update_period_sec", 0.002);
    auto_declare<double>("timing_telemetry_period_sec", 1.0);
    auto_declare<std::string>("state_topic", "~/state");
  } catch (const std::exception &exception) {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to declare parameters: %s",
                 exception.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
VelocityShapingController::command_interface_configuration() const {
  controller_interface::InterfaceConfiguration configuration;
  configuration.type =
      controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto &joint : joints_) {
    configuration.names.push_back(joint + "/" +
                                  hardware_interface::HW_IF_VELOCITY);
  }
  return configuration;
}

controller_interface::InterfaceConfiguration
VelocityShapingController::state_interface_configuration() const {
  controller_interface::InterfaceConfiguration configuration;
  configuration.type =
      controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto &joint : joints_) {
    configuration.names.push_back(joint + "/" +
                                  hardware_interface::HW_IF_POSITION);
    configuration.names.push_back(joint + "/" +
                                  hardware_interface::HW_IF_VELOCITY);
  }
  return configuration;
}

controller_interface::CallbackReturn VelocityShapingController::on_configure(
    const rclcpp_lifecycle::State & /*previous_state*/) {
  joints_ = get_node()->get_parameter("joints").as_string_array();
  max_velocity_ = get_node()->get_parameter("max_velocity").as_double_array();
  max_acceleration_ =
      get_node()->get_parameter("max_acceleration").as_double_array();
  max_jerk_ = get_node()->get_parameter("max_jerk").as_double_array();
  control_period_sec_ =
      get_node()->get_parameter("control_period_sec").as_double();
  command_timeout_sec_ =
      get_node()->get_parameter("command_timeout_sec").as_double();
  stop_timeout_sec_ = get_node()->get_parameter("stop_timeout_sec").as_double();
  activation_velocity_tolerance_ =
      get_node()->get_parameter("activation_velocity_tolerance").as_double();
  stopped_velocity_tolerance_ =
      get_node()->get_parameter("stopped_velocity_tolerance").as_double();
  stopped_acceleration_tolerance_ =
      get_node()->get_parameter("stopped_acceleration_tolerance").as_double();
  update_period_tolerance_sec_ =
      get_node()->get_parameter("update_period_tolerance_sec").as_double();
  max_update_period_sec_ =
      get_node()->get_parameter("max_update_period_sec").as_double();
  const double timing_telemetry_period_sec =
      get_node()->get_parameter("timing_telemetry_period_sec").as_double();

  if (!parameters_are_valid()) {
    return controller_interface::CallbackReturn::ERROR;
  }

  try {
    shaper_ = std::make_unique<VelocityShaper>(VelocityShaperLimits{
        max_velocity_, max_acceleration_, max_jerk_, control_period_sec_});
  } catch (const std::exception &exception) {
    RCLCPP_ERROR(get_node()->get_logger(), "Invalid shaping limits: %s",
                 exception.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  command_.assign(joints_.size(), 0.0);
  target_buffer_.writeFromNonRT(TargetCommand{});
  motion_state_.store(MotionState::kStopped);

  command_subscription_ =
      get_node()->create_subscription<std_msgs::msg::Float64MultiArray>(
          "~/commands", rclcpp::SystemDefaultsQoS().keep_last(1),
          std::bind(&VelocityShapingController::command_callback, this,
                    std::placeholders::_1));
  enable_service_ = get_node()->create_service<std_srvs::srv::SetBool>(
      "~/enable", std::bind(&VelocityShapingController::enable_callback, this,
                            std::placeholders::_1, std::placeholders::_2));
  state_publisher_ = get_node()->create_publisher<std_msgs::msg::Bool>(
      get_node()->get_parameter("state_topic").as_string(),
      rclcpp::QoS(1).reliable().transient_local());
  state_timer_ = get_node()->create_wall_timer(
      std::chrono::milliseconds(100),
      std::bind(&VelocityShapingController::publish_state, this));
  timing_telemetry_timer_ = get_node()->create_wall_timer(
      std::chrono::duration_cast<std::chrono::milliseconds>(
          std::chrono::duration<double>(timing_telemetry_period_sec)),
      std::bind(&VelocityShapingController::publish_timing_telemetry, this));
  RCLCPP_INFO(get_node()->get_logger(),
              "Velocity shaping configured: control_period_sec=%.9f "
              "max_update_period_sec=%.9f (guard uses passed update period)",
              control_period_sec_, max_update_period_sec_);
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn VelocityShapingController::on_activate(
    const rclcpp_lifecycle::State & /*previous_state*/) {
  if (state_interfaces_.size() != joints_.size() * 2) {
    RCLCPP_ERROR(get_node()->get_logger(),
                 "Expected position and velocity state interfaces");
    return controller_interface::CallbackReturn::ERROR;
  }
  for (std::size_t index = 0; index < joints_.size(); ++index) {
    const auto velocity =
        state_interfaces_[2 * index + 1].get_optional<double>();
    if (!velocity || !std::isfinite(*velocity) ||
        std::abs(*velocity) > activation_velocity_tolerance_) {
      RCLCPP_ERROR(
          get_node()->get_logger(),
          "Cannot activate velocity shaping while joint '%s' is moving",
          joints_[index].c_str());
      return controller_interface::CallbackReturn::ERROR;
    }
  }
  shaper_->reset();
  std::fill(command_.begin(), command_.end(), 0.0);
  target_buffer_.writeFromNonRT(TargetCommand{});
  motion_state_.store(MotionState::kStopped);
  active_.store(true);
  if (!write_command(command_)) {
    active_.store(false);
    publish_state();
    return controller_interface::CallbackReturn::ERROR;
  }
  publish_state();
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn VelocityShapingController::on_deactivate(
    const rclcpp_lifecycle::State & /*previous_state*/) {
  record_diagnostic(DiagnosticReason::kLifecycleDeactivate);
  if (motion_state_.load() != MotionState::kStopped) {
    shaper_->reset();
    std::fill(command_.begin(), command_.end(), 0.0);
    motion_state_.store(MotionState::kStopped);
  }
  active_.store(false);
  publish_state();
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type
VelocityShapingController::update(const rclcpp::Time &time,
                                  const rclcpp::Duration &period) {
  const auto update_start = std::chrono::steady_clock::now();
  record_update_period(update_start);
  if (!active_.load()) {
    return controller_interface::return_type::OK;
  }
  const auto state = guard_update_period(period.seconds());
  if (state == MotionState::kStopped) {
    std::fill(command_.begin(), command_.end(), 0.0);
    return write_command(command_) ? controller_interface::return_type::OK
                                   : controller_interface::return_type::ERROR;
  }
  select_shaper_target(state, time);

  const auto ruckig_start = std::chrono::steady_clock::now();
  if (!shaper_->update(command_)) {
    record_diagnostic(DiagnosticReason::kShaperFailure);
    return controller_interface::return_type::ERROR;
  }
  const auto write_start = std::chrono::steady_clock::now();
  update_max(max_ruckig_duration_ns_, elapsed_ns(ruckig_start, write_start));
  if (!write_command(command_)) {
    return controller_interface::return_type::ERROR;
  }
  const auto update_end = std::chrono::steady_clock::now();
  update_max(max_write_duration_ns_, elapsed_ns(write_start, update_end));
  update_max(max_update_duration_ns_, elapsed_ns(update_start, update_end));
  update_count_.fetch_add(1, std::memory_order_relaxed);

  if (state == MotionState::kStopping &&
      shaper_->is_stopped(stopped_velocity_tolerance_,
                          stopped_acceleration_tolerance_)) {
    return complete_stop();
  }
  return controller_interface::return_type::OK;
}

void VelocityShapingController::record_update_period(
    const std::chrono::steady_clock::time_point update_start) {
  const auto update_start_ns = static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
          update_start.time_since_epoch())
          .count());
  const auto previous_update_ns =
      last_update_time_ns_.exchange(update_start_ns);
  if (previous_update_ns != 0) {
    update_max(max_update_period_ns_, update_start_ns - previous_update_ns);
  }
}

VelocityShapingController::MotionState
VelocityShapingController::guard_update_period(const double actual_period_sec) {
  const auto state = motion_state_.load();
  if (state != MotionState::kArmed ||
      (std::isfinite(actual_period_sec) &&
       actual_period_sec <= max_update_period_sec_)) {
    return state;
  }
  late_period_count_.fetch_add(1, std::memory_order_relaxed);
  record_diagnostic(DiagnosticReason::kTimingTrip, actual_period_sec,
                    max_update_period_sec_);
  motion_state_.store(MotionState::kStopping);
  return MotionState::kStopping;
}

void VelocityShapingController::select_shaper_target(const MotionState state,
                                                     const rclcpp::Time &time) {
  if (state == MotionState::kStopping) {
    shaper_->request_stop();
    return;
  }
  const auto *target = target_buffer_.readFromRT();
  if (target != nullptr && target->valid &&
      (time - target->stamp).seconds() <= command_timeout_sec_) {
    shaper_->set_target(target->velocity);
  } else {
    shaper_->request_stop();
  }
}

controller_interface::return_type VelocityShapingController::complete_stop() {
  shaper_->reset();
  std::fill(command_.begin(), command_.end(), 0.0);
  if (!write_command(command_)) {
    return controller_interface::return_type::ERROR;
  }
  motion_state_.store(MotionState::kStopped);
  return controller_interface::return_type::OK;
}

void VelocityShapingController::record_diagnostic(
    DiagnosticReason reason, double passed_period_sec,
    double max_period_sec) noexcept {
  auto &slot = diagnostic_slots_[static_cast<std::size_t>(reason)];
  auto expected = DiagnosticSlotState::kEmpty;
  if (!slot.state.compare_exchange_strong(
          expected, DiagnosticSlotState::kWriting, std::memory_order_acquire,
          std::memory_order_relaxed)) {
    return;
  }
  slot.passed_period_sec = passed_period_sec;
  slot.max_period_sec = max_period_sec;
  slot.state.store(DiagnosticSlotState::kReady, std::memory_order_release);
}

void VelocityShapingController::publish_diagnostics() {
  // The telemetry timer is the sole consumer. Never called from update().
  for (std::size_t index = 0; index < diagnostic_slots_.size(); ++index) {
    auto &slot = diagnostic_slots_[index];
    if (slot.state.load(std::memory_order_acquire) !=
        DiagnosticSlotState::kReady) {
      continue;
    }
    switch (static_cast<DiagnosticReason>(index)) {
    case DiagnosticReason::kTimingTrip:
      RCLCPP_WARN(get_node()->get_logger(),
                  "Velocity shaping stop: reason=timing_trip "
                  "passed_period_sec=%.9f max_update_period_sec=%.9f; "
                  "shaped stop requested, explicit rearm required",
                  slot.passed_period_sec, slot.max_period_sec);
      break;
    case DiagnosticReason::kOperatorDisable:
      RCLCPP_INFO(get_node()->get_logger(),
                  "Velocity shaping stop: reason=operator_disable; "
                  "enable(false) requested a shaped stop");
      break;
    case DiagnosticReason::kLifecycleDeactivate:
      RCLCPP_INFO(get_node()->get_logger(),
                  "Velocity shaping disabled: reason=lifecycle_deactivate");
      break;
    case DiagnosticReason::kShaperFailure:
      RCLCPP_ERROR(get_node()->get_logger(),
                   "Velocity shaping failure: reason=shaper_failure; "
                   "returning ERROR");
      break;
    case DiagnosticReason::kCommandWriteFailure:
      RCLCPP_ERROR(get_node()->get_logger(),
                   "Velocity shaping failure: reason=command_write_failure; "
                   "returning ERROR");
      break;
    case DiagnosticReason::kCount:
      break;
    }
    slot.state.store(DiagnosticSlotState::kEmpty, std::memory_order_release);
  }
}

void VelocityShapingController::publish_timing_telemetry() {
  // Stops and failures remain observable without successful shaper samples.
  publish_diagnostics();
  const auto count = update_count_.exchange(0, std::memory_order_relaxed);
  if (count == 0) {
    return;
  }
  const auto to_us = [](std::uint64_t nanoseconds) {
    return static_cast<double>(nanoseconds) / 1000.0;
  };
  const auto max_period_ns =
      max_update_period_ns_.exchange(0, std::memory_order_relaxed);
  const auto max_ruckig_ns =
      max_ruckig_duration_ns_.exchange(0, std::memory_order_relaxed);
  const auto max_write_ns =
      max_write_duration_ns_.exchange(0, std::memory_order_relaxed);
  const auto max_update_ns =
      max_update_duration_ns_.exchange(0, std::memory_order_relaxed);
  const auto late_periods =
      late_period_count_.exchange(0, std::memory_order_relaxed);
  RCLCPP_INFO(
      get_node()->get_logger(),
      "Timing telemetry: samples=%lu max_period_us=%.1f max_ruckig_us=%.1f "
      "max_command_write_us=%.1f max_update_us=%.1f late_periods=%lu",
      static_cast<unsigned long>(count), to_us(max_period_ns),
      to_us(max_ruckig_ns), to_us(max_write_ns), to_us(max_update_ns),
      static_cast<unsigned long>(late_periods));
}

void VelocityShapingController::publish_state() {
  if (!state_publisher_) {
    return;
  }
  const bool enabled =
      active_.load() && motion_state_.load() == MotionState::kArmed;
  state_publisher_->publish(std_msgs::msg::Bool().set__data(enabled));
}

void VelocityShapingController::command_callback(
    const std_msgs::msg::Float64MultiArray::SharedPtr message) {
  TargetCommand target;
  target.velocity = message->data;
  target.stamp = get_node()->now();
  target.valid = target.velocity.size() == joints_.size() &&
                 std::all_of(target.velocity.begin(), target.velocity.end(),
                             [](double value) { return std::isfinite(value); });
  if (!target.valid) {
    RCLCPP_ERROR(
        get_node()->get_logger(),
        "Ignoring velocity target with invalid size or non-finite values");
  }
  target_buffer_.writeFromNonRT(target);
}

void VelocityShapingController::enable_callback(
    const std_srvs::srv::SetBool::Request::SharedPtr request,
    std_srvs::srv::SetBool::Response::SharedPtr response) {
  if (!active_.load()) {
    response->success = false;
    response->message = "Velocity shaping controller is not active";
    return;
  }

  if (request->data) {
    MotionState expected = MotionState::kStopped;
    if (!motion_state_.compare_exchange_strong(expected, MotionState::kArmed)) {
      response->success = expected == MotionState::kArmed;
      response->message = response->success
                              ? "Velocity shaping already armed"
                              : "Velocity shaping is still stopping";
      return;
    }
    target_buffer_.writeFromNonRT(TargetCommand{});
    response->success = true;
    response->message = "Velocity shaping armed";
    publish_state();
    return;
  }

  MotionState state = motion_state_.load();
  if (state == MotionState::kStopped) {
    response->success = true;
    response->message = "Velocity shaping already stopped";
    return;
  }
  record_diagnostic(DiagnosticReason::kOperatorDisable);
  motion_state_.store(MotionState::kStopping);
  const auto deadline = std::chrono::steady_clock::now() +
                        std::chrono::duration<double>(stop_timeout_sec_);
  while (std::chrono::steady_clock::now() < deadline) {
    if (motion_state_.load() == MotionState::kStopped) {
      response->success = true;
      response->message = "Velocity shaping stopped";
      publish_state();
      return;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  response->success = false;
  response->message = "Timed out waiting for velocity shaping to stop";
  publish_state();
}

bool VelocityShapingController::write_command(
    const std::vector<double> &command) {
  if (command_interfaces_.size() != command.size()) {
    record_diagnostic(DiagnosticReason::kCommandWriteFailure);
    return false;
  }
  for (std::size_t index = 0; index < command.size(); ++index) {
    if (!command_interfaces_[index].set_value(command[index])) {
      record_diagnostic(DiagnosticReason::kCommandWriteFailure);
      return false;
    }
  }
  return true;
}

bool VelocityShapingController::parameters_are_valid() const {
  const auto size = joints_.size();
  if (size == 0 || max_velocity_.size() != size ||
      max_acceleration_.size() != size || max_jerk_.size() != size) {
    RCLCPP_ERROR(
        get_node()->get_logger(),
        "joints and all limit arrays must have the same nonzero length");
    return false;
  }
  const std::vector<double> scalar_parameters{control_period_sec_,
                                              command_timeout_sec_,
                                              stop_timeout_sec_,
                                              activation_velocity_tolerance_,
                                              stopped_velocity_tolerance_,
                                              stopped_acceleration_tolerance_,
                                              update_period_tolerance_sec_,
                                              max_update_period_sec_};
  if (!std::all_of(
          scalar_parameters.begin(), scalar_parameters.end(),
          [](double value) { return std::isfinite(value) && value > 0.0; })) {
    RCLCPP_ERROR(get_node()->get_logger(),
                 "All shaping timing and tolerance values must be positive");
    return false;
  }
  return true;
}

} // namespace policy_execution_guardrails

PLUGINLIB_EXPORT_CLASS(
    policy_execution_guardrails::VelocityShapingController,
    controller_interface::ControllerInterface)