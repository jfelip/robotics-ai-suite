// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <sched.h>
#include <sys/syscall.h>
#include <sys/types.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <exception>
#include <filesystem>
#include <mutex>
#include <sstream>
#include <string>
#include <system_error>
#include <thread>

#include "intel_peg_node.hpp"
#include "node_utils.hpp"

namespace policy_execution_guardrails {

using intel_peg::PegSolveResult;

bool IntelPegNode::ParseCpuList(const std::string &spec, cpu_set_t *cpus) {
  CPU_ZERO(cpus);
  bool any = false;
  std::stringstream stream(spec);
  std::string token;
  while (std::getline(stream, token, ',')) {
    if (token.empty()) {
      continue;
    }
    const auto dash = token.find('-');
    try {
      if (dash == std::string::npos) {
        CPU_SET(std::stoi(token), cpus);
        any = true;
      } else {
        const int low = std::stoi(token.substr(0, dash));
        const int high = std::stoi(token.substr(dash + 1));
        for (int cpu = low; cpu <= high; ++cpu) {
          CPU_SET(cpu, cpus);
          any = true;
        }
      }
    } catch (const std::exception &) {
      return false;
    }
  }
  return any;
}

void IntelPegNode::ApplyExecutorThreadAffinity() {
  cpu_set_t background_cpus;
  if (ParseCpuList(params_.threading.background_cpu_affinity,
                   &background_cpus)) {
    sched_setaffinity(0, sizeof(cpu_set_t), &background_cpus);
  }
}

void IntelPegNode::ApplyControlThreadAffinity() {
  const std::string &cpu_affinity = params_.threading.cpu_affinity;
  cpu_set_t cpus;
  if (!ParseCpuList(cpu_affinity, &cpus)) {
    return;
  }
  if (sched_setaffinity(0, sizeof(cpu_set_t), &cpus) != 0) {
    RCLCPP_WARN(get_logger(), "Failed to pin control-loop thread to CPUs %s: %s",
                cpu_affinity.c_str(), std::strerror(errno));
    return;
  }
  RCLCPP_INFO(get_logger(), "Control-loop thread pinned to CPUs %s",
              cpu_affinity.c_str());
}

void IntelPegNode::ApplyControlThreadScheduling() {
  if (params_.threading.control_thread_rt_priority <= 0) {
    return;
  }
  const int min_priority = sched_get_priority_min(SCHED_FIFO);
  const int max_priority = sched_get_priority_max(SCHED_FIFO);
  const int priority = std::clamp(params_.threading.control_thread_rt_priority,
                                  min_priority, max_priority);
  sched_param scheduling_params{};
  scheduling_params.sched_priority = priority;
  if (sched_setscheduler(0, SCHED_FIFO, &scheduling_params) != 0) {
    RCLCPP_WARN(get_logger(),
                "Failed to set control-loop thread to SCHED_FIFO priority %d: "
                "%s. Grant RLIMIT_RTPRIO (see ros2_control realtime docs).",
                priority, std::strerror(errno));
    return;
  }
  RCLCPP_INFO(get_logger(), "Control-loop thread scheduling: SCHED_FIFO priority %d",
              priority);
}

void IntelPegNode::ApplyBackgroundThreadAffinity() {
  const std::string &background_cpu_affinity =
      params_.threading.background_cpu_affinity;
  cpu_set_t cpus;
  if (!ParseCpuList(background_cpu_affinity, &cpus)) {
    return;
  }
  const pid_t self_tid = static_cast<pid_t>(syscall(SYS_gettid));
  int pinned = 0;
  std::error_code error;
  for (const auto &entry :
       std::filesystem::directory_iterator("/proc/self/task", error)) {
    pid_t tid = 0;
    try {
      tid = static_cast<pid_t>(std::stoi(entry.path().filename().string()));
    } catch (const std::exception &) {
      continue;
    }
    if (tid == self_tid) {
      continue;
    }
    if (sched_setaffinity(tid, sizeof(cpu_set_t), &cpus) == 0) {
      ++pinned;
    }
  }
  RCLCPP_INFO(get_logger(), "Pinned %d background thread(s) to CPUs %s", pinned,
              background_cpu_affinity.c_str());
}

void IntelPegNode::ControlLoop() {
  // Isolate the control loop on cpu_affinity and push every other thread to
  // background_cpu_affinity so DDS/executor work cannot preempt it.
  ApplyControlThreadAffinity();
  ApplyControlThreadScheduling();
  ApplyBackgroundThreadAffinity();
  const auto period =
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
          std::chrono::duration<double>(1.0 / control_rate_));
  auto next_tick = std::chrono::steady_clock::now();
  while (rclcpp::ok() && !stop_control_thread_.load()) {
    next_tick += period;
    try {
      Update();
    } catch (const std::exception &error) {
      RCLCPP_ERROR(get_logger(), "Intel PEG control thread stopped: %s",
                   error.what());
      stop_control_thread_.store(true);
      break;
    } catch (...) {
      RCLCPP_ERROR(get_logger(),
                   "Intel PEG control thread stopped: unknown exception");
      stop_control_thread_.store(true);
      break;
    }
    std::this_thread::sleep_until(next_tick);
    if (std::chrono::steady_clock::now() > next_tick + period) {
      next_tick = std::chrono::steady_clock::now();
    }
  }
}

// One control tick: capture inputs, gate on attachment state, solve and apply
// safety recovery, then publish. Runs at `rate` on the control thread.
void IntelPegNode::Update() {
  ++control_tick_count_;
  RecordFrequencySample(&control_tick_times_);
  ControlTick tick;
  CaptureControlInputs(&tick);
  EvaluateAttachmentState(&tick);
  if (tick.source_changed) {
    RCLCPP_INFO(get_logger(), "Command source switched to '%s' (generation=%lu)",
                CommandSourceName(tick.active_source),
                static_cast<unsigned long>(tick.source_generation));
  }
  if (tick.deactivation_ramp_active) {
    UpdateDeactivationRamp();
    return;
  }
  const auto start = std::chrono::steady_clock::now();
  Eigen::VectorXd velocity = Eigen::VectorXd::Zero(tick.q.size());
  PegSolveResult result;
  if (tick.command_is_fresh) {
    SolveCommand(&tick, &velocity, &result);
  } else {
    controller_->ResetAccelerationState();
  }
  DeactivateOnUnrecoverableFault(result);
  PublishCommand(tick.command_is_fresh, velocity);
  RecordControlResult(start, tick.command_is_fresh, result);
}

void IntelPegNode::CaptureControlInputs(ControlTick *tick) {
  std::lock_guard<std::mutex> lock(state_mutex_);
  tick->deactivation_ramp_active = deactivation_ramp_active_;
  tick->attachment_snapshot.positions = joint_position_samples_;
  tick->attachment_snapshot.generation = joint_position_generation_;
  double oldest_joint_time_sec = 0.0;
  const bool joint_state_is_valid = ReadControlledJointState(
      tick->attachment_snapshot.positions, joint_velocity_samples_, tick->q,
      tick->q_dot, oldest_joint_time_sec);
  tick->twist = twist_;
  tick->joint_velocity = joint_velocity_command_;
  const auto now = std::chrono::steady_clock::now();
  const double now_sec = SteadySeconds(now);
  tick->steady_now_sec = now_sec;
  tick->attachment_snapshot.now_sec = now_sec;
  const bool joint_state_is_fresh =
      joint_state_is_valid && oldest_joint_time_sec <= now_sec &&
      now_sec - oldest_joint_time_sec <= params_.control.joint_state_timeout;
  tick->active_source = SelectCommandSource(now);
  tick->source_changed = tick->active_source != active_command_source_;
  if (tick->source_changed) {
    active_command_source_ = tick->active_source;
    ++source_transition_count_;
  }
  tick->source_generation = CommandGeneration(tick->active_source);
  tick->command_is_fresh = tick->active_source != CommandSource::kNone &&
                           joint_state_is_fresh && active_;
}

// Caller holds state_mutex_. In auto mode the current source is kept while it
// stays fresh; otherwise the first fresh source in priority order wins.
CommandSource IntelPegNode::SelectCommandSource(const SteadyTimePoint now) const {
  const double cmd_timeout = params_.control.cmd_timeout;
  const bool twist_is_fresh =
      has_twist_ &&
      std::chrono::duration<double>(now - last_twist_time_).count() <= cmd_timeout;
  const bool joint_velocity_is_fresh =
      has_joint_velocity_ &&
      std::chrono::duration<double>(now - last_joint_velocity_time_).count() <=
          cmd_timeout;
  const auto is_fresh = [&](const CommandSource source) {
    return source == CommandSource::kTwist ? twist_is_fresh
                                           : joint_velocity_is_fresh;
  };
  switch (params_.control.input_mode) {
    case InputMode::kTwist:
      return twist_is_fresh ? CommandSource::kTwist : CommandSource::kNone;
    case InputMode::kJointVelocity:
      return joint_velocity_is_fresh ? CommandSource::kJointVelocity
                                     : CommandSource::kNone;
    case InputMode::kAuto:
      break;
  }
  if (active_command_source_ != CommandSource::kNone &&
      is_fresh(active_command_source_)) {
    return active_command_source_;
  }
  for (const CommandSource candidate : params_.control.auto_command_priority) {
    if (is_fresh(candidate)) {
      return candidate;
    }
  }
  return CommandSource::kNone;
}

// Caller holds state_mutex_.
std::uint64_t IntelPegNode::CommandGeneration(const CommandSource source) const {
  switch (source) {
    case CommandSource::kTwist:
      return twist_generation_;
    case CommandSource::kJointVelocity:
      return joint_velocity_generation_;
    case CommandSource::kNone:
      break;
  }
  return 0u;
}

void IntelPegNode::EvaluateAttachmentState(ControlTick *tick) {
  // New callback generations do not invalidate this immutable tick. Arm
  // kinematics and attachments use the same captured samples; the next tick
  // consumes newer arrivals. Freshness is per required joint, not a live
  // generation equality check. All cache work is control-thread-owned.
  attachment_pose_cache_.Update(attachment_model_, tick->attachment_snapshot,
                                params_.control.joint_state_timeout);
  const bool attachment_state_valid = attachment_pose_cache_.valid();
  std::string attachment_state_message = attachment_pose_cache_.message();
  const int failed_geometry = attachment_pose_cache_.failed_geometry_index();
  if (!attachment_state_valid && failed_geometry >= 0 &&
      static_cast<std::size_t>(failed_geometry) <
          attachment_model_.collision_geometries.size()) {
    attachment_state_message = DescribeAttachmentStateError(
        attachment_model_.collision_geometries[failed_geometry],
        tick->attachment_snapshot.positions, tick->steady_now_sec,
        attachment_state_message);
  }
  const bool attachment_motion_fault = PublishAttachmentState(
      attachment_state_valid, attachment_state_message, tick);
  if (attachment_state_valid) {
    return;
  }
  tick->command_is_fresh = false;
  if (attachment_motion_fault) {
    RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Invalid attachment state after motion; solve blocked, bounded "
        "deactivation required: %s", attachment_state_message.c_str());
  } else {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                         "Waiting for required attachment state: %s",
                         attachment_state_message.c_str());
  }
}

// Returns whether an invalid attachment state follows published motion.
bool IntelPegNode::PublishAttachmentState(const bool valid,
                                          const std::string &message,
                                          ControlTick *tick) {
  std::lock_guard<std::mutex> lock(state_mutex_);
  attachment_state_valid_ = valid;
  attachment_state_message_ = valid ? "ready" : message;
  attachment_snapshot_generation_ = tick->attachment_snapshot.generation;
  attachment_evaluated_generation_ = attachment_pose_cache_.generation();
  attachment_state_remaining_sec_ =
      valid ? attachment_pose_cache_.valid_until_sec() - tick->steady_now_sec
            : 0.0;
  bool motion_fault = false;
  if (!valid) {
    has_result_ = false;
    motion_fault = has_motion_output_;
    if (active_ && has_motion_output_) {
      StartDeactivationRamp();
    }
  }
  tick->deactivation_ramp_active = deactivation_ramp_active_;
  return motion_fault;
}

void IntelPegNode::SolveCommand(ControlTick *tick, Eigen::VectorXd *velocity,
                                PegSolveResult *result) {
  try {
    const bool trace_sample = AdvanceTracePhase();
    SolveWithCollisionModel(tick, result);
    *velocity = result->velocity;
    if (trace_sample) {
      EnqueueTrace(*tick, result->nominal_velocity, *velocity);
    }
    if (!result->primary_converged || !result->cbf_converged ||
        result->clearance_violation) {
      HandleSafetyFault(*result, velocity);
    } else {
      ClearSafetyFault(*velocity);
    }
  } catch (const std::exception &error) {
    ++consecutive_safety_errors_;
    recovery_active_ = false;
    velocity->setZero();
    std::lock_guard<std::mutex> lock(state_mutex_);
    active_ = false;
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                          "[t=%.6f] Intel PEG solve failed; "
                          "controller deactivated: %s",
                          now().seconds(), error.what());
  }
}

bool IntelPegNode::AdvanceTracePhase() {
  trace_phase_ += params_.trace.rate / std::max(control_rate_, 1.0);
  const bool trace_sample = params_.trace.enabled && trace_phase_ >= 1.0;
  if (trace_sample) {
    trace_phase_ -= std::floor(trace_phase_);
  }
  return trace_sample;
}

void IntelPegNode::SolveWithCollisionModel(ControlTick *tick,
                                           PegSolveResult *result) {
  const CollisionParameters &collision = params_.collision;
  std::lock_guard<std::mutex> lock(collision_mutex_);
  for (std::size_t index = 0; index < attached_geometry_.size(); ++index) {
    const auto &pose = attachment_pose_cache_.poses()[index];
    collision_checker_.UpdateRobotAttachment(
        attached_geometry_[index].first, pose.local_transform,
        pose.origin_jacobian, pose.angular_jacobian);
  }
  if (tick->active_source == CommandSource::kJointVelocity) {
    *result = controller_->SolveJointVelocityCommand(
        *chain_, collision_checker_, tick->q, tick->q_dot, tick->joint_velocity,
        collision.env_influence_distance, collision.env_min_distance,
        collision.self_influence_distance, collision.self_min_distance,
        collision.cbf_alpha, collision.enable_env, collision.enable_self);
    tick->twist = result->task_twist;
  } else {
    *result = controller_->Solve(
        *chain_, collision_checker_, tick->q, tick->q_dot, tick->twist,
        collision.env_influence_distance, collision.env_min_distance,
        collision.self_influence_distance, collision.self_min_distance,
        collision.cbf_alpha, collision.enable_env, collision.enable_self);
  }
}

// A non-converged or clearance-violating solve enters recovery: the escape
// command is scaled down over the recovery window until clearance returns.
void IntelPegNode::HandleSafetyFault(const PegSolveResult &result,
                                     Eigen::VectorXd *velocity) {
  ++consecutive_safety_errors_;
  const auto now = std::chrono::steady_clock::now();
  if (!recovery_active_) {
    recovery_active_ = true;
    recovery_start_time_ = now;
  }
  const double recovery_elapsed =
      std::chrono::duration<double>(now - recovery_start_time_).count();
  const double recovery_scale = RecoveryEscapeScale(recovery_elapsed);
  Eigen::VectorXd target = Eigen::VectorXd::Zero(velocity->size());
  if (result.velocity.size() == velocity->size() &&
      result.velocity.allFinite()) {
    target = recovery_scale * result.velocity;
  } else if (last_valid_velocity_.size() == velocity->size()) {
    target = recovery_scale * last_valid_velocity_;
  }
  *velocity = LimitRecoveryCommand(target);
  const double recovery_exit_distance =
      std::max(params_.collision.env_min_distance,
               params_.collision.self_min_distance) +
      params_.recovery.exit_clearance;
  // Exit once clearance is restored and the safety filter converged. A non-converged primary
  // solve alone must not hold the escape open: that kept the arm in recovery for seconds.
  if (result.cbf_converged &&
      result.min_collision_distance >= recovery_exit_distance) {
    consecutive_safety_errors_ = 0;
    recovery_active_ = false;
    recovery_start_time_ = SteadyTimePoint{};
  }
  RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "[t=%.6f] Intel PEG solve status: primary=%s, cbf=%s, "
      "rows=%d, min_distance=%.6f, escape_valid=%s, "
      "clearance_violation=%s, recovery_elapsed=%.6f",
      get_clock()->now().seconds(), result.status.c_str(),
      result.cbf_status.c_str(), result.active_constraints,
      result.min_collision_distance, BoolString(result.escape_velocity_valid),
      BoolString(result.clearance_violation), recovery_elapsed);
}

void IntelPegNode::ClearSafetyFault(const Eigen::VectorXd &velocity) {
  consecutive_safety_errors_ = 0;
  last_valid_velocity_ = velocity;
  recovery_active_ = false;
  recovery_start_time_ = SteadyTimePoint{};
}

// Shapes the escape command: capped per joint, and ramped from the last published command
// by the recovery acceleration limit, so the escape starts and changes smoothly.
Eigen::VectorXd IntelPegNode::LimitRecoveryCommand(const Eigen::VectorXd &target) {
  const RecoveryParameters &recovery = params_.recovery;
  Eigen::VectorXd command = target;
  if (recovery.max_joint_speed > 0.0) {
    command = command.cwiseMax(-recovery.max_joint_speed)
                  .cwiseMin(recovery.max_joint_speed);
  }
  if (recovery.max_joint_acceleration > 0.0) {
    Eigen::VectorXd previous;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      previous = last_output_velocity_;
    }
    if (previous.size() == command.size()) {
      const double step =
          recovery.max_joint_acceleration / std::max(control_rate_, 1.0);
      command = previous + (command - previous).cwiseMax(-step).cwiseMin(step);
    }
  }
  return command;
}

double IntelPegNode::RecoveryEscapeScale(const double recovery_elapsed_sec) const {
  const RecoveryParameters &recovery = params_.recovery;
  if (recovery.duration_sec <= 0.0) {
    return 0.0;
  }
  return std::max(recovery.min_escape_scale,
                  std::clamp(1.0 - recovery_elapsed_sec / recovery.duration_sec,
                             0.0, 1.0));
}

// Deactivates when recovery times out without a valid escape, or, without a
// recovery timeout, after too many consecutive safety errors.
void IntelPegNode::DeactivateOnUnrecoverableFault(const PegSolveResult &result) {
  const double timeout_sec = params_.recovery.timeout_sec;
  const bool recovery_timed_out =
      recovery_active_ && timeout_sec > 0.0 &&
      std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                    recovery_start_time_)
              .count() >= timeout_sec;
  const bool invalid_escape_timeout =
      recovery_timed_out && !result.escape_velocity_valid;
  const bool too_many_errors =
      timeout_sec <= 0.0 && consecutive_safety_errors_ >=
                                params_.control.max_consecutive_safety_errors;
  if (!invalid_escape_timeout && !too_many_errors) {
    return;
  }
  const double recovery_elapsed =
      recovery_active_ ? std::chrono::duration<double>(
                             std::chrono::steady_clock::now() -
                             recovery_start_time_)
                             .count()
                       : 0.0;
  RCLCPP_ERROR(get_logger(),
               "[t=%.6f] Deactivating Intel PEG: reason=%s, "
               "recovery_elapsed=%.6f, recovery_timeout=%.6f, "
               "consecutive_errors=%d, escape_valid=%s, rows=%d, "
               "min_distance=%.6f, cbf_status=%s",
               now().seconds(),
               invalid_escape_timeout ? "recovery_timeout_invalid_escape"
                                      : "consecutive_safety_errors",
               recovery_elapsed, timeout_sec, consecutive_safety_errors_.load(),
               BoolString(result.escape_velocity_valid),
               result.active_constraints, result.min_collision_distance,
               result.cbf_status.c_str());
  std::lock_guard<std::mutex> lock(state_mutex_);
  active_ = false;
  controller_->ResetAccelerationState();
  recovery_active_ = false;
}

void IntelPegNode::PublishCommand(const bool command_is_fresh,
                                  const Eigen::VectorXd &velocity) {
  const bool allow_output = command_is_fresh && active_;
  output_phase_ += params_.control.output_rate / control_rate_;
  if (!(allow_output && output_phase_ >= 1.0)) {
    return;
  }
  std_msgs::msg::Float64MultiArray message;
  message.data.assign(velocity.data(), velocity.data() + velocity.size());
  publisher_->publish(message);
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    last_output_velocity_ = velocity;
    has_motion_output_ = true;
  }
  ++output_publish_count_;
  RecordFrequencySample(&output_publish_times_);
  output_phase_ -= std::floor(output_phase_);
}

void IntelPegNode::RecordControlResult(const SteadyTimePoint start,
                                       const bool command_is_fresh,
                                       const PegSolveResult &result) {
  const double elapsed_ms = std::chrono::duration<double, std::milli>(
                                std::chrono::steady_clock::now() - start)
                                .count();
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    last_solve_duration_ms_ = elapsed_ms;
    last_result_ = result;
    last_rows_ = controller_->last_rows();
    has_result_ = command_is_fresh;
  }
  RecordDurationSample(elapsed_ms);
  if (params_.control.show_stats) {
    const double total_elapsed_ms = std::chrono::duration<double, std::milli>(
                                        std::chrono::steady_clock::now() - start)
                                        .count();
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
                         "Intel PEG solve: %.3f ms", total_elapsed_ms);
  }
}

// Caller holds state_mutex_. Repeated faults must not restart the ramp.
void IntelPegNode::StartDeactivationRamp() {
  if (deactivation_ramp_active_) {
    return;
  }
  deactivation_ramp_active_ = true;
  deactivation_ramp_start_ = std::chrono::steady_clock::now();
  deactivation_ramp_initial_velocity_ = last_output_velocity_;
  const auto num_dof = static_cast<Eigen::Index>(joint_names_.size());
  if (deactivation_ramp_initial_velocity_.size() != num_dof ||
      !deactivation_ramp_initial_velocity_.allFinite()) {
    deactivation_ramp_initial_velocity_ = last_valid_velocity_;
  }
  if (deactivation_ramp_initial_velocity_.size() != num_dof ||
      !deactivation_ramp_initial_velocity_.allFinite()) {
    deactivation_ramp_initial_velocity_ = Eigen::VectorXd::Zero(num_dof);
  }
}

void IntelPegNode::UpdateDeactivationRamp() {
  Eigen::VectorXd velocity;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    const double elapsed_sec =
        std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                      deactivation_ramp_start_)
            .count();
    const double progress = std::min(
        1.0, elapsed_sec / params_.recovery.deactivation_ramp_duration_sec);
    velocity = (1.0 - progress) * deactivation_ramp_initial_velocity_;
    if (progress >= 1.0) {
      velocity.setZero();
      deactivation_ramp_active_ = false;
      active_ = false;
    }
    last_output_velocity_ = velocity;
  }
  std_msgs::msg::Float64MultiArray message;
  message.data.assign(velocity.data(), velocity.data() + velocity.size());
  publisher_->publish(message);
  ++output_publish_count_;
  RecordFrequencySample(&output_publish_times_);
}

} // namespace policy_execution_guardrails
