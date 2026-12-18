// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "node_parameters.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <initializer_list>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace policy_execution_guardrails {
namespace {

using intel_peg::PegControllerOptions;

template <typename T>
struct ParameterBinding {
  const char *name;
  T default_value;
  T *target;
};

template <typename T>
void DeclareParameters(rclcpp::Node &node,
                       std::initializer_list<ParameterBinding<T>> bindings) {
  for (const ParameterBinding<T> &binding : bindings) {
    *binding.target =
        node.declare_parameter<T>(binding.name, binding.default_value);
  }
}

[[noreturn]] void ThrowInvalid(const char *name, const std::string &requirement) {
  throw std::invalid_argument(std::string(name) + " " + requirement);
}

void RequireNonEmpty(const char *name, const std::string &value,
                     const char *purpose) {
  if (value.empty()) {
    ThrowInvalid(name, std::string("is required: set it to ") + purpose);
  }
}

void RequirePositive(const char *name, const double value) {
  if (!(std::isfinite(value) && value > 0.0)) {
    ThrowInvalid(name, "must be finite and greater than zero");
  }
}

void RequireNonNegative(const char *name, const double value) {
  if (!(std::isfinite(value) && value >= 0.0)) {
    ThrowInvalid(name, "must be finite and nonnegative");
  }
}

void RequireAtLeast(const char *name, const std::int64_t value,
                    const std::int64_t minimum) {
  if (value < minimum) {
    ThrowInvalid(name, "must be at least " + std::to_string(minimum));
  }
}

void RequireUnitInterval(const char *name, const double value) {
  if (!(std::isfinite(value) && value >= 0.0 && value <= 1.0)) {
    ThrowInvalid(name, "must be finite and within [0, 1]");
  }
}

// Influence distances must not be smaller than their minimum distances.
void RequireDistancePair(const char *influence_name, const double influence,
                         const char *minimum_name, const double minimum) {
  RequireNonNegative(minimum_name, minimum);
  if (!(std::isfinite(influence) && influence >= minimum)) {
    ThrowInvalid(influence_name, std::string("must be finite and not smaller than ") +
                                     minimum_name);
  }
}

InputMode ParseInputMode(const std::string &value) {
  if (value == "auto") {
    return InputMode::kAuto;
  }
  if (value == "twist") {
    return InputMode::kTwist;
  }
  if (value == "joint_velocity") {
    return InputMode::kJointVelocity;
  }
  ThrowInvalid("input_mode", "must be 'auto', 'twist', or 'joint_velocity'");
}

CommandSource ParseCommandSource(const std::string &value) {
  if (value == "twist") {
    return CommandSource::kTwist;
  }
  if (value == "joint_velocity") {
    return CommandSource::kJointVelocity;
  }
  return CommandSource::kNone;
}

// Comma-separated, whitespace-insensitive; both sources exactly once.
std::array<CommandSource, 2> ParseAutoCommandPriority(const std::string &value) {
  std::vector<CommandSource> sources;
  std::stringstream stream(value);
  std::string item;
  while (std::getline(stream, item, ',')) {
    item.erase(std::remove_if(item.begin(), item.end(),
                              [](const unsigned char character) {
                                return std::isspace(character);
                              }),
               item.end());
    if (!item.empty()) {
      sources.push_back(ParseCommandSource(item));
    }
  }
  const auto count = [&sources](const CommandSource source) {
    return std::count(sources.begin(), sources.end(), source);
  };
  if (sources.size() != 2 || count(CommandSource::kTwist) != 1 ||
      count(CommandSource::kJointVelocity) != 1) {
    ThrowInvalid("auto_command_priority",
                 "must contain 'twist' and 'joint_velocity' exactly once");
  }
  return {sources[0], sources[1]};
}

// The method selects the collision-row flavor: it owns the refresh strategy and the
// self-pair round-robin. intel_peg is the flagship, intel_peg_dense_cached_rr.
void ApplyMethodPreset(const std::string &method, PegControllerOptions *options) {
  if (method == "intel_peg" || method == "intel_peg_dense_cached_rr") {
    options->collision_refresh_strategy = 1;
    options->collision_self_round_robin = true;
  } else if (method == "intel_peg_dense_cached") {
    options->collision_refresh_strategy = 0;
    options->collision_self_round_robin = false;
  } else if (method == "intel_peg_dense") {
    options->collision_refresh_strategy = 0;
    options->collision_self_round_robin = false;
    options->collision_update_period = 1;
  } else {
    throw std::invalid_argument(
        "method must be intel_peg, intel_peg_dense_cached_rr, intel_peg_dense_cached or "
        "intel_peg_dense");
  }
}

void DeclareRobotParameters(rclcpp::Node &node, RobotParameters *robot) {
  DeclareParameters<std::string>(node, {
      {"robot_urdf", "", &robot->urdf_path},
      {"base_frame", "world", &robot->base_frame},
      {"ee_frame", "", &robot->ee_frame},
  });
  RequireNonEmpty("robot_urdf", robot->urdf_path,
                  "the path of the robot URDF file");
  RequireNonEmpty("ee_frame", robot->ee_frame,
                  "the end-effector link of the controlled chain");
}

void DeclareInterfaceParameters(rclcpp::Node &node,
                                InterfaceParameters *interfaces) {
  DeclareParameters<std::string>(node, {
      {"activate_srv_name", "~/enable", &interfaces->activate_service},
      {"state_topic", "~/state", &interfaces->state_topic},
      {"twist_input_topic", "~/twist_cmd", &interfaces->twist_input_topic},
      {"joint_velocity_input_topic", "~/joint_velocity_cmd",
       &interfaces->joint_velocity_input_topic},
      {"joint_state_topic", "joint_states", &interfaces->joint_state_topic},
      {"attachment_joint_state_topic", "",
       &interfaces->attachment_joint_state_topic},
      {"joint_vel_output_topic", "~/joint_velocity_out",
       &interfaces->joint_velocity_output_topic},
      {"esdf_volume_topic", "/field/esdf", &interfaces->esdf_volume_topic},
      {"esdf_enable_service", "~/esdf_enable",
       &interfaces->esdf_enable_service},
      {"debug_marker_topic", "debug/marker_array",
       &interfaces->debug_marker_topic},
  });
}

void DeclareControlParameters(rclcpp::Node &node, ControlParameters *control) {
  control->rate = node.declare_parameter<int>("rate", 1000);
  RequireAtLeast("rate", control->rate, 1);
  DeclareParameters<double>(node, {
      {"output_rate", static_cast<double>(control->rate), &control->output_rate},
      {"cmd_timeout", 0.2, &control->cmd_timeout},
      {"joint_state_timeout", 0.5, &control->joint_state_timeout},
  });
  RequirePositive("output_rate", control->output_rate);
  RequirePositive("cmd_timeout", control->cmd_timeout);
  RequirePositive("joint_state_timeout", control->joint_state_timeout);
  control->max_consecutive_safety_errors =
      node.declare_parameter<int>("max_consecutive_safety_errors", 5);
  RequireAtLeast("max_consecutive_safety_errors",
                 control->max_consecutive_safety_errors, 1);
  control->input_mode =
      ParseInputMode(node.declare_parameter<std::string>("input_mode", "auto"));
  control->auto_command_priority = ParseAutoCommandPriority(
      node.declare_parameter<std::string>("auto_command_priority",
                                          "joint_velocity,twist"));
  control->show_stats = node.declare_parameter<bool>("show_stats", false);
}

void DeclareRecoveryParameters(rclcpp::Node &node, RecoveryParameters *recovery) {
  DeclareParameters<double>(node, {
      {"deactivation_zero_duration_sec", 0.5, &recovery->duration_sec},
      {"recovery_timeout_sec", 0.5, &recovery->timeout_sec},
      {"deactivation_ramp_duration_sec", 0.06,
       &recovery->deactivation_ramp_duration_sec},
      {"recovery_min_escape_scale", 0.25, &recovery->min_escape_scale},
      {"recovery_exit_clearance", 0.01, &recovery->exit_clearance},
      {"recovery_max_joint_speed", 0.0, &recovery->max_joint_speed},
      {"recovery_max_joint_acceleration", 0.0,
       &recovery->max_joint_acceleration},
  });
  RequireNonNegative("deactivation_zero_duration_sec", recovery->duration_sec);
  RequireNonNegative("recovery_timeout_sec", recovery->timeout_sec);
  RequirePositive("deactivation_ramp_duration_sec",
                  recovery->deactivation_ramp_duration_sec);
  RequireUnitInterval("recovery_min_escape_scale", recovery->min_escape_scale);
  RequireNonNegative("recovery_exit_clearance", recovery->exit_clearance);
  RequireNonNegative("recovery_max_joint_speed", recovery->max_joint_speed);
  RequireNonNegative("recovery_max_joint_acceleration",
                     recovery->max_joint_acceleration);
}

void DeclareDiagnosticsParameters(rclcpp::Node &node,
                                  DiagnosticsParameters *diagnostics) {
  DeclareParameters<double>(node, {
      {"diagnostics_rate", 1.0, &diagnostics->rate},
      {"debug_marker_rate", 10.0, &diagnostics->debug_marker_rate},
  });
  RequirePositive("diagnostics_rate", diagnostics->rate);
  RequireNonNegative("debug_marker_rate", diagnostics->debug_marker_rate);
}

void DeclareTraceParameters(rclcpp::Node &node, TraceParameters *trace) {
  trace->enabled = node.declare_parameter<bool>("peg_trace_enabled", false);
  trace->rate = node.declare_parameter<double>("peg_trace_rate", 100.0);
  trace->queue_capacity =
      node.declare_parameter<int>("peg_trace_queue_capacity", 4096);
  RequirePositive("peg_trace_rate", trace->rate);
  RequireAtLeast("peg_trace_queue_capacity", trace->queue_capacity, 1);
}

void DeclareEsdfParameters(rclcpp::Node &node, EsdfParameters *esdf) {
  esdf->frame_id = node.declare_parameter<std::string>("esdf_frame_id", "");
  esdf->configuration_id =
      node.declare_parameter<std::int64_t>("esdf_configuration_id", 0);
  RequireAtLeast("esdf_configuration_id", esdf->configuration_id, 0);
  DeclareParameters<bool>(node, {
      {"enable_esdf_subscription", true, &esdf->enable_subscription},
      {"esdf_require_mask_applied", true, &esdf->require_mask_applied},
  });
  esdf->stale_timeout_sec =
      node.declare_parameter<double>("esdf_stale_timeout_sec", 0.5);
  RequirePositive("esdf_stale_timeout_sec", esdf->stale_timeout_sec);
  DeclareParameters<std::vector<std::string>>(node, {
      {"esdf_mesh_high_priority_links", {}, &esdf->high_priority_links},
      {"esdf_collision_excluded_links", {}, &esdf->collision_excluded_links},
  });
}

void DeclareCollisionParameters(rclcpp::Node &node,
                                CollisionParameters *collision) {
  collision->disabled_pairs_json =
      node.declare_parameter<std::string>("disabled_collision_pairs", "[]");
  DeclareParameters<bool>(node, {
      {"enable_env_collision", false, &collision->enable_env},
      {"enable_self_collision", false, &collision->enable_self},
  });
  DeclareParameters<double>(node, {
      {"collision_influence_distance", 0.1, &collision->env_influence_distance},
      {"collision_min_distance", 0.02, &collision->env_min_distance},
      {"finger_collision_min_distance", 0.0,
       &collision->finger_env_min_distance},
      {"self_collision_influence_distance", 0.1,
       &collision->self_influence_distance},
      {"self_collision_min_distance", 0.02, &collision->self_min_distance},
      {"collision_cbf_alpha", 1.0, &collision->cbf_alpha},
  });
  RequireDistancePair("collision_influence_distance",
                      collision->env_influence_distance,
                      "collision_min_distance", collision->env_min_distance);
  RequireDistancePair("self_collision_influence_distance",
                      collision->self_influence_distance,
                      "self_collision_min_distance",
                      collision->self_min_distance);
  RequirePositive("collision_cbf_alpha", collision->cbf_alpha);
}

void DeclareThreadingParameters(rclcpp::Node &node,
                                ThreadingParameters *threading) {
  DeclareParameters<std::string>(node, {
      {"cpu_affinity", "", &threading->cpu_affinity},
      {"background_cpu_affinity", "", &threading->background_cpu_affinity},
  });
  threading->control_thread_rt_priority =
      node.declare_parameter<int>("control_thread_rt_priority", 98);
}

void DeclareJointLimitParameters(rclcpp::Node &node,
                                 JointLimitParameters *limits,
                                 PegControllerOptions *options) {
  DeclareParameters<std::vector<double>>(node, {
      {"joint_resting_positions", {}, &limits->resting_positions},
      {"peg_max_joint_acceleration_limits", {}, &limits->acceleration_limits},
      {"peg_max_joint_jerk_limits", {}, &limits->jerk_limits},
      {"peg_null_space_joint_weights", {}, &options->null_space_joint_weights},
      {"peg_joint_upper_limit_caps", {}, &limits->upper_limit_caps},
  });
  DeclareParameters<double>(node, {
      {"peg_joint_speed_limit", 0.0, &options->joint_speed_limit},
      {"joint_limit_damping_range", 0.0, &options->joint_limit_damping_range},
      {"joint_limit_damping_gain", 0.0, &options->joint_limit_damping_gain},
      {"joint_limit_hard_stop_margin", 0.0,
       &options->joint_limit_hard_stop_margin},
  });
  DeclareParameters<bool>(node, {
      {"peg_enable_joint_position_limits", true,
       &options->enable_joint_position_limits},
      {"peg_enable_joint_velocity_limits", true,
       &options->enable_joint_velocity_limits},
      {"peg_enable_acceleration_limits", true,
       &options->enable_acceleration_limits},
      {"peg_enable_jerk_limits", true, &options->enable_jerk_limits},
  });
}

void DeclareEsdfQueryParameters(rclcpp::Node &node,
                                PegControllerOptions *options) {
  DeclareParameters<int>(node, {
      {"esdf_mesh_max_witnesses", 16, &options->esdf_max_witnesses},
      {"esdf_mesh_priority_witnesses_per_link", 0,
       &options->esdf_priority_witnesses_per_link},
      {"esdf_mesh_vertex_budget", 0, &options->esdf_vertex_query_budget},
      {"esdf_mesh_max_cache_age", 20, &options->esdf_max_cache_age_generations},
      {"esdf_min_persistence_generations", 2,
       &options->esdf_min_persistence_generations},
      {"peg_esdf_max_cache_age_steps", 20, &options->esdf_max_cache_age_steps},
      {"peg_esdf_empty_clear_samples", 2, &options->esdf_empty_clear_samples},
  });
  DeclareParameters<double>(node, {
      {"peg_esdf_influence_distance", 0.12, &options->esdf_influence_distance},
      {"peg_esdf_min_distance", 0.05, &options->esdf_min_distance},
  });
  RequireAtLeast("esdf_min_persistence_generations",
                 options->esdf_min_persistence_generations, 1);
  RequireAtLeast("esdf_mesh_max_cache_age",
                 options->esdf_max_cache_age_generations, 1);
}

void DeclareCollisionQueryParameters(rclcpp::Node &node,
                                     PegControllerOptions *options) {
  options->collision_update_period =
      node.declare_parameter<int>("peg_collision_update_period", 33);
  ApplyMethodPreset(node.declare_parameter<std::string>("method", "intel_peg"),
                    options);
  DeclareParameters<int>(node, {
      {"peg_collision_env_pair_budget", 0, &options->collision_env_pair_budget},
      {"peg_collision_self_pair_budget", 0,
       &options->collision_self_pair_budget},
      {"peg_collision_max_row_age", 0, &options->collision_max_row_age},
      {"collision_velocity_search_bands", 3,
       &options->collision_velocity_search_bands},
  });
  options->collision_velocity_modulation_enabled = node.declare_parameter<bool>(
      "collision_velocity_modulation_enabled", true);
  DeclareParameters<double>(node, {
      {"collision_velocity_joint_speed_scale", 0.2,
       &options->collision_velocity_joint_speed_scale},
      {"collision_velocity_reaction_time", 0.2,
       &options->collision_velocity_reaction_time},
      {"collision_velocity_braking_acceleration", 1.0,
       &options->collision_velocity_braking_acceleration},
      {"collision_velocity_min_distance_time", 0.05,
       &options->collision_velocity_min_distance_time},
      {"collision_velocity_max_influence_distance", 0.2,
       &options->collision_velocity_max_influence_distance},
      {"collision_velocity_max_min_distance", 0.06,
       &options->collision_velocity_max_min_distance},
  });
  // The method preset may override the declared update period.
  RequireAtLeast("peg_collision_update_period",
                 options->collision_update_period, 1);
  RequireAtLeast("peg_collision_env_pair_budget",
                 options->collision_env_pair_budget, 0);
  RequireAtLeast("peg_collision_self_pair_budget",
                 options->collision_self_pair_budget, 0);
  RequireAtLeast("peg_collision_max_row_age", options->collision_max_row_age, 0);
}

void DeclareDenseQpParameters(rclcpp::Node &node,
                              intel_peg::DenseQpOptions *options) {
  options->max_iterations = node.declare_parameter<int>("peg_qp_max_iterations", 10);
  DeclareParameters<double>(node, {
      {"peg_qp_rho", 1.0, &options->rho},
      {"peg_qp_sigma", 1e-6, &options->sigma},
      {"peg_qp_eps_abs", 1e-4, &options->eps_abs},
      {"peg_qp_eps_rel", 1e-4, &options->eps_rel},
  });
  RequireAtLeast("peg_qp_max_iterations", options->max_iterations, 1);
  RequirePositive("peg_qp_rho", options->rho);
  RequirePositive("peg_qp_sigma", options->sigma);
  RequirePositive("peg_qp_eps_abs", options->eps_abs);
  RequireNonNegative("peg_qp_eps_rel", options->eps_rel);
}

void DeclareSolverParameters(rclcpp::Node &node, const int rate,
                             SolverParameters *solver) {
  PegControllerOptions &options = solver->controller;
  options.dt = 1.0 / static_cast<double>(rate);
  DeclareParameters<double>(node, {
      {"null_space_gain", 0.01, &options.null_space_gain},
      {"joint_limit_gain", 0.1, &options.joint_limit_gain},
      {"qp_null_space_weight", 0.02, &options.qp_null_space_weight},
      {"peg_primary_orientation_weight", 1.0,
       &options.primary_orientation_weight},
      {"qp_regularisation", 1e-6, &options.qp_regularisation},
      {"peg_dls_damping", 1e-3, &options.dls_damping},
  });
  RequireNonNegative("null_space_gain", options.null_space_gain);
  RequireNonNegative("joint_limit_gain", options.joint_limit_gain);
  RequireNonNegative("qp_null_space_weight", options.qp_null_space_weight);
  RequireNonNegative("peg_primary_orientation_weight",
                     options.primary_orientation_weight);
  RequirePositive("qp_regularisation", options.qp_regularisation);
  DeclareParameters<std::string>(node, {
      {"peg_primary_solver", "qp", &options.primary_solver},
      {"joint_velocity_processing_mode", "twist_round_trip",
       &options.joint_velocity_processing_mode},
  });
  options.safety_filter_enabled =
      node.declare_parameter<bool>("peg_safety_filter_enabled", true);
  DeclareDenseQpParameters(node, &solver->dense_qp);
  solver->cbf.qp_options = solver->dense_qp;
  DeclareParameters<double>(node, {
      {"peg_cbf_escape_velocity", 0.1, &solver->cbf.v_escape},
      {"peg_cbf_escape_alpha", 2.0, &solver->cbf.alpha_escape},
      {"peg_cbf_max_avoidance_velocity", 0.1,
       &solver->cbf.max_collision_avoidance_velocity},
  });
}

struct ConfigurationSection {
  const char *name;
  std::vector<const char *> parameters;
};

} // namespace

const char *InputModeName(const InputMode mode) {
  switch (mode) {
    case InputMode::kTwist:
      return "twist";
    case InputMode::kJointVelocity:
      return "joint_velocity";
    case InputMode::kAuto:
      break;
  }
  return "auto";
}

const char *CommandSourceName(const CommandSource source) {
  switch (source) {
    case CommandSource::kTwist:
      return "twist";
    case CommandSource::kJointVelocity:
      return "joint_velocity";
    case CommandSource::kNone:
      break;
  }
  return "none";
}

NodeParameters DeclareAndLoadParameters(rclcpp::Node &node) {
  NodeParameters parameters;
  DeclareRobotParameters(node, &parameters.robot);
  DeclareInterfaceParameters(node, &parameters.interfaces);
  DeclareRecoveryParameters(node, &parameters.recovery);
  DeclareTraceParameters(node, &parameters.trace);
  DeclareControlParameters(node, &parameters.control);
  DeclareDiagnosticsParameters(node, &parameters.diagnostics);
  DeclareEsdfParameters(node, &parameters.esdf);
  DeclareThreadingParameters(node, &parameters.threading);
  DeclareJointLimitParameters(node, &parameters.joint_limits,
                              &parameters.solver.controller);
  DeclareSolverParameters(node, parameters.control.rate, &parameters.solver);
  DeclareEsdfQueryParameters(node, &parameters.solver.controller);
  DeclareCollisionQueryParameters(node, &parameters.solver.controller);
  DeclareCollisionParameters(node, &parameters.collision);
  return parameters;
}

std::string FormatEffectiveConfiguration(const rclcpp::Node &node) {
  const ConfigurationSection sections[] = {
      {"robot", {"robot_urdf", "base_frame", "ee_frame"}},
      {"control",
       {"rate", "output_rate", "cmd_timeout", "joint_state_timeout",
        "joint_state_topic", "attachment_joint_state_topic",
        "twist_input_topic", "input_mode", "auto_command_priority",
        "joint_velocity_input_topic", "joint_velocity_processing_mode",
        "joint_vel_output_topic", "activate_srv_name",
        "deactivation_zero_duration_sec", "recovery_timeout_sec",
        "deactivation_ramp_duration_sec", "recovery_min_escape_scale",
        "recovery_exit_clearance"}},
      {"collision",
       {"enable_self_collision", "enable_env_collision",
        "collision_influence_distance", "collision_min_distance",
        "finger_collision_min_distance",
        "self_collision_influence_distance", "self_collision_min_distance",
        "method", "peg_collision_update_period",
        "peg_collision_env_pair_budget", "peg_collision_self_pair_budget"}},
      {"esdf",
       {"enable_esdf_subscription", "esdf_volume_topic", "esdf_frame_id",
        "esdf_require_mask_applied", "esdf_stale_timeout_sec",
        "esdf_min_persistence_generations", "esdf_mesh_vertex_budget",
        "esdf_mesh_max_witnesses", "esdf_mesh_high_priority_links",
        "esdf_collision_excluded_links"}},
      {"limits_and_solver",
       {"peg_max_joint_acceleration_limits", "peg_max_joint_jerk_limits",
        "joint_limit_damping_range", "joint_limit_damping_gain",
        "joint_limit_hard_stop_margin", "peg_qp_max_iterations",
        "peg_qp_eps_abs", "peg_qp_eps_rel", "peg_primary_solver",
        "peg_primary_orientation_weight",
        "peg_dls_damping", "peg_esdf_influence_distance",
        "peg_esdf_min_distance", "peg_esdf_max_cache_age_steps",
        "peg_esdf_empty_clear_samples", "peg_safety_filter_enabled",
        "peg_enable_joint_position_limits", "peg_enable_joint_velocity_limits",
        "peg_enable_acceleration_limits", "peg_enable_jerk_limits"}},
      {"runtime",
       {"diagnostics_rate", "debug_marker_rate", "show_stats", "cpu_affinity",
        "background_cpu_affinity", "control_thread_rt_priority"}},
  };
  std::ostringstream configuration;
  configuration << "Effective Intel PEG configuration:\n";
  for (const ConfigurationSection &section : sections) {
    configuration << "\n" << section.name << ":\n";
    for (const char *name : section.parameters) {
      configuration << "  " << name << ": "
                    << node.get_parameter(name).value_to_string() << "\n";
    }
  }
  return configuration.str();
}

} // namespace policy_execution_guardrails
