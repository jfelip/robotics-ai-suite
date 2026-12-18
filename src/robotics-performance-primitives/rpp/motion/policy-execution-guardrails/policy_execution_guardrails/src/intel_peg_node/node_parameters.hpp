// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include <rclcpp/node.hpp>

#include "policy_execution_guardrails/intel_peg/cbf_safety_filter.hpp"
#include "policy_execution_guardrails/intel_peg/dense_qp.hpp"
#include "policy_execution_guardrails/intel_peg/peg_controller.hpp"

namespace policy_execution_guardrails {

enum class InputMode { kAuto, kTwist, kJointVelocity };

enum class CommandSource { kNone, kTwist, kJointVelocity };

const char *InputModeName(InputMode mode);
const char *CommandSourceName(CommandSource source);

struct RobotParameters {
  std::string urdf_path;
  std::string base_frame;
  std::string ee_frame;
};

struct InterfaceParameters {
  std::string activate_service;
  std::string state_topic;
  std::string twist_input_topic;
  std::string joint_velocity_input_topic;
  std::string joint_state_topic;
  std::string attachment_joint_state_topic;
  std::string joint_velocity_output_topic;
  std::string esdf_volume_topic;
  std::string esdf_enable_service;
  std::string debug_marker_topic;
};

struct ControlParameters {
  int rate{0};
  double output_rate{0.0};
  double cmd_timeout{0.0};
  double joint_state_timeout{0.0};
  int max_consecutive_safety_errors{0};
  InputMode input_mode{InputMode::kAuto};
  std::array<CommandSource, 2> auto_command_priority{};
  bool show_stats{false};
};

struct RecoveryParameters {
  // Escape-scale decay window, declared as deactivation_zero_duration_sec.
  double duration_sec{0.0};
  double timeout_sec{0.0};
  double deactivation_ramp_duration_sec{0.0};
  double min_escape_scale{0.0};
  double exit_clearance{0.0};
  // Per-joint speed cap of the recovery command (rad/s; 0 disables).
  double max_joint_speed{0.0};
  // Acceleration limit of the recovery command, applied to the last published
  // command so the escape ramps in instead of stepping (rad/s^2; 0 disables).
  double max_joint_acceleration{0.0};
};

struct DiagnosticsParameters {
  double rate{0.0};
  double debug_marker_rate{0.0};
};

struct TraceParameters {
  bool enabled{false};
  double rate{0.0};
  int queue_capacity{0};
};

struct EsdfParameters {
  std::string frame_id;
  std::int64_t configuration_id{0};
  bool enable_subscription{false};
  bool require_mask_applied{false};
  double stale_timeout_sec{0.0};
  std::vector<std::string> collision_excluded_links;
  std::vector<std::string> high_priority_links;
};

struct CollisionParameters {
  bool enable_env{false};
  bool enable_self{false};
  double env_influence_distance{0.0};
  double env_min_distance{0.0};
  // Environment minimum of the finger links (0 uses env_min_distance).
  double finger_env_min_distance{0.0};
  double self_influence_distance{0.0};
  double self_min_distance{0.0};
  double cbf_alpha{0.0};
  std::string disabled_pairs_json;
};

// Per-joint values; their sizes are checked against the loaded robot model.
struct JointLimitParameters {
  // Per-joint caps of the upper limit (rad). A value >= 0 leaves the URDF limit; a negative
  // value lowers it, so the joint stays away from its singularity. Empty caps nothing.
  std::vector<double> upper_limit_caps;
  std::vector<double> resting_positions;
  std::vector<double> acceleration_limits;
  std::vector<double> jerk_limits;
};

struct SolverParameters {
  intel_peg::PegControllerOptions controller;
  intel_peg::DenseQpOptions dense_qp;
  intel_peg::CbfSafetyFilterOptions cbf;
};

struct ThreadingParameters {
  std::string cpu_affinity;
  std::string background_cpu_affinity;
  int control_thread_rt_priority{0};
};

struct NodeParameters {
  RobotParameters robot;
  InterfaceParameters interfaces;
  ControlParameters control;
  RecoveryParameters recovery;
  DiagnosticsParameters diagnostics;
  TraceParameters trace;
  EsdfParameters esdf;
  CollisionParameters collision;
  JointLimitParameters joint_limits;
  SolverParameters solver;
  ThreadingParameters threading;
};

// Declares every node parameter and returns the validated startup values.
// Throws std::invalid_argument naming the first invalid parameter.
NodeParameters DeclareAndLoadParameters(rclcpp::Node &node);

// Human-readable summary of the effective behaviour-relevant parameters.
std::string FormatEffectiveConfiguration(const rclcpp::Node &node);

} // namespace policy_execution_guardrails
