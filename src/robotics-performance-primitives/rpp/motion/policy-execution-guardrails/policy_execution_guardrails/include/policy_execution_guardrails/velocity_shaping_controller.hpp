// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <controller_interface/controller_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include "policy_execution_guardrails/velocity_shaper.hpp"

namespace policy_execution_guardrails {

class VelocityShapingController
    : public controller_interface::ControllerInterface {
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration
  command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration
  state_interface_configuration() const override;
  controller_interface::CallbackReturn
  on_configure(const rclcpp_lifecycle::State &previous_state) override;
  controller_interface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State &previous_state) override;
  controller_interface::CallbackReturn
  on_deactivate(const rclcpp_lifecycle::State &previous_state) override;
  controller_interface::return_type
  update(const rclcpp::Time &time, const rclcpp::Duration &period) override;

private:
  enum class MotionState : std::uint8_t { kStopped, kArmed, kStopping };

  enum class DiagnosticReason : std::size_t {
    kTimingTrip,
    kOperatorDisable,
    kLifecycleDeactivate,
    kShaperFailure,
    kCommandWriteFailure,
    kCount
  };
  enum class DiagnosticSlotState : std::uint8_t { kEmpty, kWriting, kReady };
  static_assert(std::atomic<DiagnosticSlotState>::is_always_lock_free,
                "Diagnostic recording must be lock-free");

  // One mailbox per reason preserves the first pending event, even if a
  // different failure or lifecycle transition follows before the timer runs.
  // Repeats coalesce until consumed. A single CAS attempt bounds producer work;
  // release/acquire ownership protects the non-atomic payload without a lock.
  struct DiagnosticSlot {
    std::atomic<DiagnosticSlotState> state{DiagnosticSlotState::kEmpty};
    double passed_period_sec{0.0};
    double max_period_sec{0.0};
  };

  struct TargetCommand {
    std::vector<double> velocity;
    rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
    bool valid{false};
  };

  void
  command_callback(const std_msgs::msg::Float64MultiArray::SharedPtr message);
  void enable_callback(const std_srvs::srv::SetBool::Request::SharedPtr request,
                       std_srvs::srv::SetBool::Response::SharedPtr response);
  void record_diagnostic(DiagnosticReason reason,
                         double passed_period_sec = 0.0,
                         double max_period_sec = 0.0) noexcept;
  void publish_diagnostics();
  void publish_timing_telemetry();
  void publish_state();
  bool write_command(const std::vector<double> &command);
  bool parameters_are_valid() const;
  // update() steps; called only from the real-time thread.
  void record_update_period(std::chrono::steady_clock::time_point update_start);
  MotionState guard_update_period(double actual_period_sec);
  void select_shaper_target(MotionState state, const rclcpp::Time &time);
  controller_interface::return_type complete_stop();

  std::vector<std::string> joints_;
  std::vector<double> max_velocity_;
  std::vector<double> max_acceleration_;
  std::vector<double> max_jerk_;
  double control_period_sec_{0.0};
  double command_timeout_sec_{0.0};
  double stop_timeout_sec_{0.0};
  double activation_velocity_tolerance_{0.0};
  double stopped_velocity_tolerance_{0.0};
  double stopped_acceleration_tolerance_{0.0};
  double update_period_tolerance_sec_{0.0};
  double max_update_period_sec_{0.0};

  std::unique_ptr<VelocityShaper> shaper_;
  std::vector<double> command_;
  realtime_tools::RealtimeBuffer<TargetCommand> target_buffer_;
  std::atomic<MotionState> motion_state_{MotionState::kStopped};
  std::atomic<bool> active_{false};
  std::atomic<std::uint64_t> late_period_count_{0};
  std::atomic<std::uint64_t> last_update_time_ns_{0};
  std::atomic<std::uint64_t> max_update_period_ns_{0};
  std::atomic<std::uint64_t> max_ruckig_duration_ns_{0};
  std::atomic<std::uint64_t> max_write_duration_ns_{0};
  std::atomic<std::uint64_t> max_update_duration_ns_{0};
  std::atomic<std::uint64_t> update_count_{0};
  std::array<DiagnosticSlot, static_cast<std::size_t>(DiagnosticReason::kCount)>
      diagnostic_slots_{};

  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr
      command_subscription_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_service_;
  rclcpp::TimerBase::SharedPtr timing_telemetry_timer_;
  rclcpp::TimerBase::SharedPtr state_timer_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr state_publisher_;
};

} // namespace policy_execution_guardrails