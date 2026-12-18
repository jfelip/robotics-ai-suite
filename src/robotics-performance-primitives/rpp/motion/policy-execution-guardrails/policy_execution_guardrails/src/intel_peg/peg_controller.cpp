// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "policy_execution_guardrails/intel_peg/esdf_collision_rows.hpp"
#include "policy_execution_guardrails/intel_peg/peg_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <utility>
#include <vector>

#include <Eigen/QR>

namespace policy_execution_guardrails::intel_peg {
namespace {

// Scales the whole command so that its largest joint speed is at most the limit.
Eigen::VectorXd ScaleToJointSpeedLimit(const Eigen::VectorXd &velocity,
                                       const double limit) {
  if (limit <= 0.0) {
    return velocity;
  }
  const double peak = velocity.cwiseAbs().maxCoeff();
  if (!(peak > limit)) {
    return velocity;
  }
  return velocity * (limit / peak);
}

void ThrowInvalidDimensions(const char *message) {
  throw std::invalid_argument(message);
}

bool IsUsableLimitVector(const Eigen::Ref<const Eigen::VectorXd> &values,
                         const int num_dof) {
  if (values.size() != num_dof) {
    return false;
  }
  for (int i = 0; i < values.size(); ++i) {
    if (std::isfinite(values[i]) && values[i] > 0.0) {
      return true;
    }
  }
  return false;
}

int DerivedPairBudget(const int total, const int requested_budget,
                      const int period) {
  if (total <= 0) {
    return 0;
  }
  const int derived_budget =
      std::max(1, (total + std::max(period, 1) - 1) / std::max(period, 1));
  if (requested_budget > 0) {
    return std::min(std::max(requested_budget, derived_budget), total);
  }
  return derived_budget;
}

int PriorityPairBudget(const int budget) {
  return budget >= 4 ? std::max(1, budget / 4) : 0;
}

bool WindowWrapsCycle(const int start, const int count, const int total) {
  return total > 0 && count > 0 && (count >= total || start + count >= total);
}

bool WindowContainsIndex(const int index, const int start, const int count,
                         const int total) {
  if (total <= 0 || count <= 0) {
    return false;
  }
  const auto offset =
      (static_cast<std::int64_t>(index) - start + total) % total;
  return offset < std::min(count, total);
}

void ValidateSolverOptions(const PegControllerOptions &options) {
  if (options.primary_solver != "qp" && options.primary_solver != "dls" &&
      options.primary_solver != "pinv") {
    throw std::invalid_argument(
        "primary_solver must be 'qp', 'dls', or 'pinv'");
  }
  if (options.joint_velocity_processing_mode != "twist_round_trip" &&
      options.joint_velocity_processing_mode != "direct_joint_space") {
    throw std::invalid_argument(
        "joint_velocity_processing_mode must be 'twist_round_trip' or "
        "'direct_joint_space'");
  }
  if (!std::isfinite(options.dls_damping) || options.dls_damping < 0.0) {
    throw std::invalid_argument("dls_damping must be finite and nonnegative");
  }
}

void ValidateEsdfOptions(const PegControllerOptions &options) {
  if (!std::isfinite(options.esdf_influence_distance) ||
      !std::isfinite(options.esdf_min_distance) ||
      options.esdf_min_distance < 0.0 ||
      options.esdf_influence_distance < options.esdf_min_distance) {
    throw std::invalid_argument(
        "ESDF distances must be finite, nonnegative, and ordered");
  }
  if (options.esdf_max_cache_age_steps < 1) {
    throw std::invalid_argument("esdf_max_cache_age_steps must be positive");
  }
  if (options.esdf_empty_clear_samples < 1) {
    throw std::invalid_argument("esdf_empty_clear_samples must be positive");
  }
}

// Eligible self-pair schedule index of an ordered geometry key, or -1.
int SelfScheduleIndexForKey(
    const PrimitiveFclCollisionChecker &collision_checker, const int self_total,
    const std::pair<int, int> &key) {
  for (int schedule_index = 0; schedule_index < self_total; ++schedule_index) {
    const auto window =
        collision_checker.SelfPairGeometryKeysForWindow(schedule_index, 1);
    if (!window.empty() && window.front() == key) {
      return schedule_index;
    }
  }
  return -1;
}

void AppendSelfScheduleIndex(
    const PrimitiveFclCollisionChecker &collision_checker, const int self_total,
    const std::pair<int, int> &key, std::vector<int> *schedule_indices) {
  const int schedule_index =
      SelfScheduleIndexForKey(collision_checker, self_total, key);
  if (schedule_index >= 0) {
    schedule_indices->push_back(schedule_index);
  }
}

FclCollisionRows MergeRows(const FclCollisionRows &collision_rows,
                           const FclCollisionRows &esdf_rows) {
  const int collision_count = collision_rows.distances.size();
  const int esdf_count = esdf_rows.distances.size();
  const int count = collision_count + esdf_count;
  FclCollisionRows result;
  result.distances = Eigen::VectorXd::Zero(count);
  result.gradients = Eigen::MatrixXd::Zero(count, collision_rows.gradients.cols());
  result.d_min = Eigen::VectorXd::Zero(count);
  result.alpha = Eigen::VectorXd::Zero(count);
  result.robot_indices = Eigen::VectorXi::Constant(count, -1);
  result.obstacle_indices = Eigen::VectorXi::Constant(count, -1);
  result.robot_link_indices = Eigen::VectorXi::Constant(count, -1);
  result.obstacle_link_indices = Eigen::VectorXi::Constant(count, -1);
  result.robot_source_link_indices = Eigen::VectorXi::Constant(count, -1);
  result.obstacle_source_link_indices = Eigen::VectorXi::Constant(count, -1);
  result.is_self_collision = Eigen::VectorXi::Zero(count);
  result.row_ages = Eigen::VectorXi::Zero(count);
  result.robot_points = Eigen::MatrixXd::Zero(count, 3);
  result.obstacle_points = Eigen::MatrixXd::Zero(count, 3);
  result.env_candidate_pairs = collision_rows.env_candidate_pairs;
  result.env_exact_queries = collision_rows.env_exact_queries;
  result.self_candidate_pairs = collision_rows.self_candidate_pairs;
  result.self_exact_queries = collision_rows.self_exact_queries;
  result.esdf_count = esdf_count;
  result.source_generation = esdf_rows.source_generation != 0u
      ? esdf_rows.source_generation : collision_rows.source_generation;
  if (collision_count > 0) {
    result.distances.head(collision_count) = collision_rows.distances;
    result.gradients.topRows(collision_count) = collision_rows.gradients;
    result.d_min.head(collision_count) = collision_rows.d_min;
    result.alpha.head(collision_count) = collision_rows.alpha;
    result.robot_indices.head(collision_count) = collision_rows.robot_indices;
    result.obstacle_indices.head(collision_count) = collision_rows.obstacle_indices;
    result.robot_link_indices.head(collision_count) = collision_rows.robot_link_indices;
    result.obstacle_link_indices.head(collision_count) = collision_rows.obstacle_link_indices;
    if (collision_rows.robot_source_link_indices.size() == collision_count) {
      result.robot_source_link_indices.head(collision_count) =
          collision_rows.robot_source_link_indices;
    }
    if (collision_rows.obstacle_source_link_indices.size() == collision_count) {
      result.obstacle_source_link_indices.head(collision_count) =
          collision_rows.obstacle_source_link_indices;
    }
    result.is_self_collision.head(collision_count) = collision_rows.is_self_collision;
    result.row_ages.head(collision_count) = collision_rows.row_ages;
    result.robot_points.topRows(collision_count) = collision_rows.robot_points;
    result.obstacle_points.topRows(collision_count) = collision_rows.obstacle_points;
  }
  if (esdf_count > 0) {
    result.distances.tail(esdf_count) = esdf_rows.distances;
    result.gradients.bottomRows(esdf_count) = esdf_rows.gradients;
    result.d_min.tail(esdf_count) = esdf_rows.d_min;
    result.alpha.tail(esdf_count) = esdf_rows.alpha;
    result.robot_indices.tail(esdf_count) = esdf_rows.robot_indices;
    result.robot_link_indices.tail(esdf_count) = esdf_rows.robot_link_indices;
    result.row_ages.tail(esdf_count) = esdf_rows.row_ages;
    if (esdf_rows.robot_source_link_indices.size() == esdf_count) {
      result.robot_source_link_indices.tail(esdf_count) =
          esdf_rows.robot_source_link_indices;
    }
    if (esdf_rows.obstacle_source_link_indices.size() == esdf_count) {
      result.obstacle_source_link_indices.tail(esdf_count) =
          esdf_rows.obstacle_source_link_indices;
    }
    result.is_self_collision.tail(esdf_count) = esdf_rows.is_self_collision;
    result.robot_points.bottomRows(esdf_count) = esdf_rows.robot_points;
    result.obstacle_points.bottomRows(esdf_count) = esdf_rows.obstacle_points;
  }
  return result;
}

} // namespace

struct PegController::CollisionQuery {
  KinematicChain &chain;
  PrimitiveFclCollisionChecker &checker;
  const Eigen::Ref<const Eigen::VectorXd> &q;
  double env_influence_distance;
  double env_min_distance;
  double self_influence_distance;
  double self_min_distance;
  double cbf_alpha;
  bool enable_env_collision;
  bool enable_self_collision;

  FclCollisionRows RowsForPairIndices(const std::vector<int> &env_indices,
                                      const std::vector<int> &self_indices) const {
    return checker.ComputeGeometryRowsForPairIndices(
        chain, q, env_influence_distance, env_min_distance,
        self_influence_distance, self_min_distance, cbf_alpha, env_indices,
        self_indices);
  }
};

struct PegController::PairQueryTally {
  int env_candidate_pairs{0};
  int env_exact_queries{0};
  int self_candidate_pairs{0};
  int self_exact_queries{0};

  void AddEnvironment(const FclCollisionRows &rows) {
    env_candidate_pairs += rows.env_candidate_pairs;
    env_exact_queries += rows.env_exact_queries;
  }

  void AddSelf(const FclCollisionRows &rows) {
    self_candidate_pairs += rows.self_candidate_pairs;
    self_exact_queries += rows.self_exact_queries;
  }
};

PegController::PegController(
    const Eigen::Ref<const Eigen::VectorXd> &q_min,
    const Eigen::Ref<const Eigen::VectorXd> &q_max,
    const Eigen::Ref<const Eigen::VectorXd> &v_max,
    const Eigen::Ref<const Eigen::VectorXd> &q_mid,
    const Eigen::Ref<const Eigen::VectorXd> &acceleration_limits,
    const Eigen::Ref<const Eigen::VectorXd> &jerk_limits,
    PegControllerOptions options, DenseQpOptions dense_qp_options,
    CbfSafetyFilterOptions cbf_options)
    : num_dof_(q_min.size()), q_min_(q_min), q_max_(q_max), v_max_(v_max),
      q_mid_(q_mid), options_(options), primary_qp_(dense_qp_options),
      cbf_filter_(num_dof_, cbf_options) {
  NormalizeOptions();
  if (num_dof_ <= 0 || q_max.size() != num_dof_ || v_max.size() != num_dof_ ||
      q_mid.size() != num_dof_) {
    ThrowInvalidDimensions(
        "PEG controller limit dimensions do not match");
  }
  if (IsUsableLimitVector(acceleration_limits, num_dof_)) {
    acceleration_limits_ = acceleration_limits;
    has_acceleration_limits_ = true;
  } else {
    acceleration_limits_ = Eigen::VectorXd::Zero(num_dof_);
  }
  if (IsUsableLimitVector(jerk_limits, num_dof_)) {
    jerk_limits_ = jerk_limits;
    has_jerk_limits_ = true;
  } else {
    jerk_limits_ = Eigen::VectorXd::Zero(num_dof_);
  }
  ResizeWorkspace(num_dof_);
}

void PegController::ResetCollisionCache() {
  has_cached_rows_ = false;
  last_collision_checker_ = nullptr;
  last_collision_topology_revision_ = 0u;
  last_collision_pose_revision_ = 0u;
  last_robot_pose_revisions_.clear();
  changed_attachment_geometries_.clear();
  step_index_ = 0;
  last_full_refresh_step_ = 0;
  env_refresh_cursor_ = 0;
  self_refresh_cursor_ = 0;
  esdf_vertex_cursor_ = 0;
  collision_row_cache_.clear();
  esdf_row_cache_.clear();
  esdf_persistence_.clear();
  last_esdf_rows_filtered_for_persistence_ = 0;
  last_esdf_persistence_generation_ = 0u;
  esdf_empty_sample_streak_ = 0;
  last_env_pairs_refreshed_ = 0;
  last_self_pairs_refreshed_ = 0;
  last_max_collision_row_age_ = 0;
  last_cached_collision_rows_ = 0;
  last_rows_dropped_for_age_ = 0;
  last_forced_age_refreshes_ = 0;
  last_collision_refresh_cycle_complete_ = false;
}

void PegController::ResetAccelerationState() {
  previous_acceleration_.setZero();
}

void PegController::set_options(PegControllerOptions options) {
  options_ = options;
  NormalizeOptions();
  ResetCollisionCache();
}

void PegController::NormalizeOptions() {
  ValidateSolverOptions(options_);
  ValidateEsdfOptions(options_);
  options_.joint_limit_damping_range =
    std::max(options_.joint_limit_damping_range, 0.0);
  options_.joint_limit_damping_gain =
    std::max(options_.joint_limit_damping_gain, 0.0);
  options_.joint_limit_hard_stop_margin =
    std::max(options_.joint_limit_hard_stop_margin, 0.0);
  if (options_.collision_update_period < 1) {
    options_.collision_update_period = 1;
  }
  if (options_.collision_refresh_strategy != 1) {
    options_.collision_refresh_strategy = 0;
  }
  if (options_.collision_max_row_age < 1) {
    options_.collision_max_row_age = options_.collision_update_period;
  }
}

void PegController::ValidateVector(
    const Eigen::Ref<const Eigen::VectorXd> &value, const char *message) const {
  if (value.size() != num_dof_) {
    ThrowInvalidDimensions(message);
  }
}

void PegController::ResizeWorkspace(const int num_dof) {
  hessian_ = Eigen::MatrixXd::Zero(num_dof, num_dof);
  gradient_ = Eigen::VectorXd::Zero(num_dof);
  identity_constraints_ = Eigen::MatrixXd::Identity(num_dof, num_dof);
  velocity_lower_ = Eigen::VectorXd::Zero(num_dof);
  velocity_upper_ = Eigen::VectorXd::Zero(num_dof);
  q_dot_ns_ = Eigen::VectorXd::Zero(num_dof);
  primary_velocity_ = Eigen::VectorXd::Zero(num_dof);
  previous_acceleration_ = Eigen::VectorXd::Zero(num_dof);
}

void PegController::ComputeVelocityBounds(
    const Eigen::Ref<const Eigen::VectorXd> &q,
    const Eigen::Ref<const Eigen::VectorXd> &q_dot) {
  const double dt = std::max(options_.dt, 1e-12);
  for (int i = 0; i < num_dof_; ++i) {
    double lower = -1e6;
    double upper = 1e6;
    if (options_.enable_joint_position_limits &&
        options_.enable_joint_velocity_limits) {
      lower = std::max((q_min_[i] - q[i]) / dt, -v_max_[i]);
      upper = std::min((q_max_[i] - q[i]) / dt, v_max_[i]);
    } else if (options_.enable_joint_position_limits) {
      lower = (q_min_[i] - q[i]) / dt;
      upper = (q_max_[i] - q[i]) / dt;
    } else if (options_.enable_joint_velocity_limits) {
      lower = -v_max_[i];
      upper = v_max_[i];
    }

    if (options_.enable_acceleration_limits && has_acceleration_limits_) {
      const double dv = acceleration_limits_[i] * dt;
      lower = std::max(lower, q_dot[i] - dv);
      upper = std::min(upper, q_dot[i] + dv);
    }
    if (options_.enable_jerk_limits && has_jerk_limits_) {
      const double da = jerk_limits_[i] * dt;
      lower = std::max(lower, q_dot[i] + (previous_acceleration_[i] - da) * dt);
      upper = std::min(upper, q_dot[i] + (previous_acceleration_[i] + da) * dt);
    }
    if (options_.enable_joint_position_limits &&
        options_.joint_limit_hard_stop_margin > 0.0) {
      const bool upper_stop =
          q[i] >= q_max_[i] - options_.joint_limit_hard_stop_margin;
      const bool lower_stop =
          q[i] <= q_min_[i] + options_.joint_limit_hard_stop_margin;
      if (upper_stop) {
        upper = 0.0;
        lower = std::min(lower, 0.0);
      }
      if (lower_stop) {
        lower = 0.0;
        upper = std::max(upper, 0.0);
      }
    }
    if (lower > upper) {
      const double midpoint = 0.5 * (lower + upper);
      lower = midpoint;
      upper = midpoint;
    }
    velocity_lower_[i] = lower;
    velocity_upper_[i] = upper;
  }
}

bool PegController::SolvePrimaryQp(
    const Eigen::Ref<const Eigen::MatrixXd> &jacobian,
    const Eigen::Ref<const Eigen::VectorXd> &twist,
    const Eigen::Ref<const Eigen::VectorXd> &q) {
  const double alpha_ns = options_.qp_null_space_weight;
  const double eps = options_.qp_regularisation;

  if (options_.primary_solver == "pinv") {
    primary_velocity_ = jacobian.completeOrthogonalDecomposition().pseudoInverse() *
                        twist;
    return primary_velocity_.allFinite();
  }
  if (options_.primary_solver == "dls") {
    const Eigen::MatrixXd task_hessian =
        jacobian * jacobian.transpose();
    const Eigen::VectorXd task_solution =
        (task_hessian + options_.dls_damping * options_.dls_damping *
                             Eigen::MatrixXd::Identity(task_hessian.rows(),
                                                       task_hessian.cols()))
            .ldlt()
            .solve(twist);
    primary_velocity_.noalias() = jacobian.transpose() * task_solution;
    return primary_velocity_.allFinite();
  }

  q_dot_ns_.setZero();
  if (options_.null_space_gain > 0.0) {
    q_dot_ns_.noalias() = -options_.null_space_gain * (q - q_mid_);
    if (!options_.null_space_joint_weights.empty()) {
      for (int i = 0; i < num_dof_; ++i) {
        q_dot_ns_[i] *= options_.null_space_joint_weights[static_cast<std::size_t>(i)];
      }
    }
  }
  if (options_.enable_joint_position_limits && options_.joint_limit_gain > 0.0) {
    for (int i = 0; i < num_dof_; ++i) {
      const double distance =
          std::min(q[i] - q_min_[i], q_max_[i] - q[i]);
      const double influence =
          options_.joint_limit_damping_range > 0.0
              ? std::max(0.0, 1.0 - distance / options_.joint_limit_damping_range)
              : 0.0;
      if (influence > 0.0 && options_.joint_limit_damping_gain > 0.0) {
        q_dot_ns_[i] = 0.0;
      } else {
        const double range = std::max(q_max_[i] - q_min_[i], 1e-9);
        const double d_h = (q[i] - q_mid_[i]) / (range * range * num_dof_);
        q_dot_ns_[i] -= options_.joint_limit_gain * d_h;
      }
    }
  }

  // Rows 3-5 of the twist are angular. Their weight trades orientation tracking against
  // position tracking in the primary task; 1.0 leaves the task unchanged.
  Eigen::MatrixXd weighted_jacobian = jacobian;
  Eigen::VectorXd weighted_twist = twist;
  const double orientation_weight = options_.primary_orientation_weight;
  if (orientation_weight != 1.0) {
    weighted_jacobian.bottomRows(3) *= orientation_weight;
    weighted_twist.tail(3) *= orientation_weight;
  }
  hessian_.noalias() = weighted_jacobian.transpose() * weighted_jacobian;
  hessian_.diagonal().array() += alpha_ns + eps;
  if (options_.enable_joint_position_limits &&
      options_.joint_limit_damping_range > 0.0 &&
      options_.joint_limit_damping_gain > 0.0) {
    for (int i = 0; i < num_dof_; ++i) {
      const double distance =
          std::min(q[i] - q_min_[i], q_max_[i] - q[i]);
      const double influence = std::max(
          0.0, 1.0 - distance / options_.joint_limit_damping_range);
      hessian_(i, i) += options_.joint_limit_damping_gain * influence;
    }
  }
  gradient_.noalias() =
      -weighted_jacobian.transpose() * weighted_twist - alpha_ns * q_dot_ns_;

  const DenseQpResult result =
      primary_qp_.Solve(hessian_, gradient_, identity_constraints_,
                        velocity_lower_, velocity_upper_);
  primary_velocity_ = result.solution;
  return result.converged;
}

const FclCollisionRows &PegController::RowsForStep(const CollisionQuery &query,
                                                  bool *refreshed) {
  if (options_.collision_refresh_strategy == 1) {
    return RoundRobinRowsForStep(query, refreshed);
  }

  const int period = std::max(options_.collision_update_period, 1);
  const int max_age = std::max(options_.collision_max_row_age, 1);
  const int cached_age = step_index_ - last_full_refresh_step_;
  const bool age_refresh = has_cached_rows_ && cached_age > max_age;
  const bool period_refresh = step_index_ % period == 0;
  const bool should_update = !has_cached_rows_ || period_refresh || age_refresh ||
                             !changed_attachment_geometries_.empty();
  last_env_pairs_refreshed_ = 0;
  last_self_pairs_refreshed_ = 0;
  last_rows_dropped_for_age_ = 0;
  last_forced_age_refreshes_ = age_refresh ? 1 : 0;
  last_collision_refresh_cycle_complete_ = false;
  if (should_update) {
    cached_rows_ = query.checker.ComputeRows(
        query.chain, query.q, query.env_influence_distance,
        query.env_min_distance, query.self_influence_distance,
        query.self_min_distance, query.cbf_alpha, query.enable_env_collision,
        query.enable_self_collision);
    last_full_refresh_step_ = step_index_;
    has_cached_rows_ = true;
  }
  const int row_age = std::max(0, step_index_ - last_full_refresh_step_);
  cached_rows_.row_ages = Eigen::VectorXi::Constant(
      static_cast<int>(cached_rows_.distances.size()), row_age);
  last_max_collision_row_age_ = row_age;
  last_cached_collision_rows_ = static_cast<int>(cached_rows_.distances.size());
  if (should_update) {
    last_env_pairs_refreshed_ = cached_rows_.env_candidate_pairs;
    last_self_pairs_refreshed_ = cached_rows_.self_candidate_pairs;
    last_collision_refresh_cycle_complete_ = true;
  }
  if (refreshed != nullptr) {
    *refreshed = should_update;
  }
  ++step_index_;
  return cached_rows_;
}

void PegController::StoreRowsInCache(const FclCollisionRows &rows,
                                           const int step_index) {
  for (int row_index = 0; row_index < rows.distances.size(); ++row_index) {
    CachedCollisionRow row;
    row.distance = rows.distances[row_index];
    row.gradient = rows.gradients.row(row_index).transpose();
    row.d_min = rows.d_min[row_index];
    row.alpha = rows.alpha[row_index];
    row.robot_index = rows.robot_indices[row_index];
    row.obstacle_index = rows.obstacle_indices[row_index];
    row.robot_link_index =
        rows.robot_link_indices.size() == rows.distances.size()
            ? rows.robot_link_indices[row_index]
            : -1;
    row.obstacle_link_index =
        rows.obstacle_link_indices.size() == rows.distances.size()
            ? rows.obstacle_link_indices[row_index]
            : -1;
    row.robot_source_link_index =
      rows.robot_source_link_indices.size() == rows.distances.size()
        ? rows.robot_source_link_indices[row_index]
        : -1;
    row.obstacle_source_link_index =
      rows.obstacle_source_link_indices.size() == rows.distances.size()
        ? rows.obstacle_source_link_indices[row_index]
        : -1;
    row.is_self_collision = rows.is_self_collision[row_index];
    row.robot_point = rows.robot_points.row(row_index).transpose();
    row.obstacle_point = rows.obstacle_points.row(row_index).transpose();
    row.last_refreshed_step = step_index;
    row.source_generation = rows.source_generation;
    collision_row_cache_[{row.is_self_collision, row.robot_index,
                          row.obstacle_index}] = std::move(row);
  }
}

void PegController::StoreEsdfRowsInCache(
    const FclCollisionRows &rows, const int step_index) {
  last_esdf_rows_filtered_for_persistence_ = 0;
  const bool new_generation =
      rows.source_generation != 0u &&
      rows.source_generation != last_esdf_persistence_generation_;
  if (new_generation) {
    last_esdf_persistence_generation_ = rows.source_generation;
  }
  for (int row_index = 0; row_index < rows.distances.size(); ++row_index) {
    CachedCollisionRow row;
    row.distance = rows.distances[row_index];
    row.gradient = rows.gradients.row(row_index).transpose();
    row.d_min = rows.d_min[row_index];
    row.alpha = rows.alpha[row_index];
    row.robot_index = rows.robot_indices[row_index];
    row.robot_link_index = rows.robot_link_indices[row_index];
    row.robot_source_link_index =
      rows.robot_source_link_indices.size() == rows.distances.size()
        ? rows.robot_source_link_indices[row_index]
        : -1;
    row.obstacle_source_link_index =
      rows.obstacle_source_link_indices.size() == rows.distances.size()
        ? rows.obstacle_source_link_indices[row_index]
        : -1;
    row.robot_point = rows.robot_points.row(row_index).transpose();
    row.obstacle_point = rows.obstacle_points.row(row_index).transpose();
    row.last_refreshed_step = step_index;
    const CollisionPairKey key{2, row.robot_index, row.robot_link_index};
    auto &persistence = esdf_persistence_[key];
    if (rows.source_generation != 0u &&
        persistence.last_generation != rows.source_generation) {
      persistence.last_generation = rows.source_generation;
      persistence.consecutive_generations =
          std::max(persistence.consecutive_generations, 0) + 1;
    }
    if (options_.esdf_min_persistence_generations > 1 &&
        persistence.consecutive_generations <
            options_.esdf_min_persistence_generations) {
      ++last_esdf_rows_filtered_for_persistence_;
      continue;
    }
    esdf_row_cache_[key] = std::move(row);
  }
  if (new_generation) {
    for (auto &[unused_key, persistence] : esdf_persistence_) {
      (void)unused_key;
      if (persistence.last_generation != rows.source_generation) {
        persistence.consecutive_generations = 0;
      }
    }
  }
}

FclCollisionRows PegController::PackEsdfRows(
    const int num_dof, const int current_step,
    const std::uint64_t current_generation,
    const PrimitiveFclCollisionChecker &collision_checker) {
  const int max_age = std::max(options_.esdf_max_cache_age_generations, 1);
  for (auto it = esdf_row_cache_.begin(); it != esdf_row_cache_.end();) {
    const int step_age = std::max(0, current_step - it->second.last_refreshed_step);
    const bool step_expired = step_age > options_.esdf_max_cache_age_steps;
    const bool generation_expired =
      current_generation != 0u && it->second.source_generation != 0u &&
        current_generation > it->second.source_generation &&
        current_generation - it->second.source_generation >
        static_cast<std::uint64_t>(max_age);
    if (step_expired || generation_expired) {
      it = esdf_row_cache_.erase(it);
    } else {
      ++it;
    }
  }
  FclCollisionRows result;
  std::vector<const CachedCollisionRow *> rows;
  rows.reserve(esdf_row_cache_.size());
  for (const auto &[key, row] : esdf_row_cache_) {
    rows.push_back(&row);
  }
  std::sort(rows.begin(), rows.end(), [](const auto *left, const auto *right) {
    return left->distance < right->distance;
  });
  std::vector<int> identities;
  std::vector<bool> priority;
  identities.reserve(rows.size());
  priority.reserve(rows.size());
  for (const auto *row : rows) {
    const int identity = row->robot_source_link_index >= 0 ? row->robot_source_link_index
                                                           : row->robot_link_index;
    identities.push_back(identity);
    priority.push_back(collision_checker.IsEsdfPrioritySourceLink(identity));
  }
  std::vector<const CachedCollisionRow *> kept;
  for (const std::size_t index : SelectWitnessRows(
           identities, priority, options_.esdf_max_witnesses,
           options_.esdf_priority_witnesses_per_link)) {
    kept.push_back(rows[index]);
  }
  rows = std::move(kept);
  const int count = static_cast<int>(rows.size());
  result.distances = Eigen::VectorXd::Zero(count);
  result.gradients = Eigen::MatrixXd::Zero(count, num_dof);
  result.d_min = Eigen::VectorXd::Zero(count);
  result.alpha = Eigen::VectorXd::Zero(count);
  result.robot_indices = Eigen::VectorXi::Zero(count);
  result.obstacle_indices = Eigen::VectorXi::Constant(count, -1);
  result.robot_link_indices = Eigen::VectorXi::Constant(count, -1);
  result.obstacle_link_indices = Eigen::VectorXi::Constant(count, -1);
  result.robot_source_link_indices = Eigen::VectorXi::Constant(count, -1);
  result.obstacle_source_link_indices = Eigen::VectorXi::Constant(count, -1);
  result.is_self_collision = Eigen::VectorXi::Constant(count, 2);
  result.row_ages = Eigen::VectorXi::Zero(count);
  result.robot_points = Eigen::MatrixXd::Zero(count, 3);
  result.obstacle_points = Eigen::MatrixXd::Zero(count, 3);
  result.source_generation = current_generation;
  int index = 0;
  for (const CachedCollisionRow *row : rows) {
    result.distances[index] = row->distance;
    result.gradients.row(index) = row->gradient.transpose();
    result.d_min[index] = row->d_min;
    result.alpha[index] = row->alpha;
    result.robot_indices[index] = row->robot_index;
    result.robot_link_indices[index] = row->robot_link_index;
    result.robot_source_link_indices[index] = row->robot_source_link_index;
    result.obstacle_source_link_indices[index] = row->obstacle_source_link_index;
    result.row_ages[index] = current_step - row->last_refreshed_step;
    result.robot_points.row(index) = row->robot_point.transpose();
    result.obstacle_points.row(index) = row->obstacle_point.transpose();
    ++index;
  }
  return result;
}

FclCollisionRows PegController::PackCachedRows(const CollisionQuery &query,
                                              const PairQueryTally &tally) {
  const int num_dof = query.chain.num_dof();
  const int current_step = step_index_;
  const int max_allowed_age = std::max(options_.collision_max_row_age, 1);
  std::vector<const CachedCollisionRow *> rows;
  std::map<std::pair<int, int>, const CachedCollisionRow *>
      best_self_rows_by_source_pair;
  rows.reserve(collision_row_cache_.size());
  last_max_collision_row_age_ = 0;
  last_rows_dropped_for_age_ = 0;

  for (auto it = collision_row_cache_.begin();
       it != collision_row_cache_.end();) {
    const CachedCollisionRow &cached = it->second;
    const bool enabled =
        cached.is_self_collision ? query.enable_self_collision
                                 : query.enable_env_collision;
    if (!enabled) {
      ++it;
      continue;
    }
    const int row_age = std::max(0, current_step - cached.last_refreshed_step);
    if (row_age > max_allowed_age) {
      it = collision_row_cache_.erase(it);
      ++last_rows_dropped_for_age_;
      continue;
    }
    if (cached.is_self_collision) {
      const int robot_identity = cached.robot_source_link_index >= 0
                                     ? cached.robot_source_link_index
                                     : cached.robot_link_index;
      const int obstacle_identity = cached.obstacle_source_link_index >= 0
                                        ? cached.obstacle_source_link_index
                                        : cached.obstacle_link_index;
      const auto key = std::minmax(robot_identity, obstacle_identity);
      auto [best, inserted] = best_self_rows_by_source_pair.emplace(key, &cached);
      // Select only after age filtering. Geometry-key order breaks equal
      // distances exactly as the checker's full eligible schedule does.
      if (!inserted && cached.distance < best->second->distance) {
        best->second = &cached;
      }
    } else {
      rows.push_back(&cached);
    }
    ++it;
  }
  for (const auto &entry : best_self_rows_by_source_pair) {
    rows.push_back(entry.second);
  }

  FclCollisionRows result;
  const int count = static_cast<int>(rows.size());
  result.distances = Eigen::VectorXd::Zero(count);
  result.gradients = Eigen::MatrixXd::Zero(count, num_dof);
  result.d_min = Eigen::VectorXd::Zero(count);
  result.alpha = Eigen::VectorXd::Zero(count);
  result.robot_indices = Eigen::VectorXi::Zero(count);
  result.obstacle_indices = Eigen::VectorXi::Zero(count);
  result.robot_link_indices = Eigen::VectorXi::Constant(count, -1);
  result.obstacle_link_indices = Eigen::VectorXi::Constant(count, -1);
  result.robot_source_link_indices = Eigen::VectorXi::Constant(count, -1);
  result.obstacle_source_link_indices = Eigen::VectorXi::Constant(count, -1);
  result.is_self_collision = Eigen::VectorXi::Zero(count);
  result.row_ages = Eigen::VectorXi::Zero(count);
  result.robot_points = Eigen::MatrixXd::Zero(count, 3);
  result.obstacle_points = Eigen::MatrixXd::Zero(count, 3);
  result.env_candidate_pairs = tally.env_candidate_pairs;
  result.env_exact_queries = tally.env_exact_queries;
  result.self_candidate_pairs = tally.self_candidate_pairs;
  result.self_exact_queries = tally.self_exact_queries;
  for (int row_index = 0; row_index < count; ++row_index) {
    const CachedCollisionRow &row = *rows[row_index];
    const int row_age = std::max(0, current_step - row.last_refreshed_step);
    last_max_collision_row_age_ =
        std::max(last_max_collision_row_age_, row_age);
    result.distances[row_index] = row.distance;
    result.gradients.row(row_index) = row.gradient.transpose();
    result.d_min[row_index] = row.d_min;
    result.alpha[row_index] = row.alpha;
    result.robot_indices[row_index] = row.robot_index;
    result.obstacle_indices[row_index] = row.obstacle_index;
    result.robot_link_indices[row_index] = row.robot_link_index;
    result.obstacle_link_indices[row_index] = row.obstacle_link_index;
    result.robot_source_link_indices[row_index] = row.robot_source_link_index;
    result.obstacle_source_link_indices[row_index] = row.obstacle_source_link_index;
    result.is_self_collision[row_index] = row.is_self_collision;
    result.row_ages[row_index] = row_age;
    result.robot_points.row(row_index) = row.robot_point.transpose();
    result.obstacle_points.row(row_index) = row.obstacle_point.transpose();
  }
  last_cached_collision_rows_ = count;
  return result;
}

const FclCollisionRows &
PegController::RoundRobinRowsForStep(const CollisionQuery &query,
                                     bool *refreshed) {
  last_env_pairs_refreshed_ = 0;
  last_self_pairs_refreshed_ = 0;
  last_rows_dropped_for_age_ = 0;
  last_forced_age_refreshes_ = 0;
  last_collision_refresh_cycle_complete_ = false;

  bool did_refresh = true;
  if (has_cached_rows_) {
    did_refresh = RefreshRoundRobinRows(query);
  } else {
    SeedRoundRobinCache(query);
  }
  if (refreshed != nullptr) {
    *refreshed = did_refresh;
  }
  ++step_index_;
  return cached_rows_;
}

void PegController::SeedRoundRobinCache(const CollisionQuery &query) {
  const FclCollisionRows seed_rows =
      query.checker.ComputeGeometryRowsForPairWindow(
          query.chain, query.q, query.env_influence_distance,
          query.env_min_distance, query.self_influence_distance,
          query.self_min_distance, query.cbf_alpha, query.enable_env_collision,
          query.enable_self_collision, 0, query.checker.EnvironmentPairCount(),
          0, query.checker.SelfPairCount());
  collision_row_cache_.clear();
  StoreRowsInCache(seed_rows, step_index_);
  has_cached_rows_ = true;
  last_full_refresh_step_ = step_index_;
  last_env_pairs_refreshed_ = seed_rows.env_candidate_pairs;
  last_self_pairs_refreshed_ = seed_rows.self_candidate_pairs;
  last_collision_refresh_cycle_complete_ = true;
  PairQueryTally tally;
  tally.AddEnvironment(seed_rows);
  tally.AddSelf(seed_rows);
  cached_rows_ = PackCachedRows(query, tally);
}

bool PegController::RefreshRoundRobinRows(const CollisionQuery &query) {
  const int period = std::max(options_.collision_update_period, 1);
  const int env_total =
      query.enable_env_collision ? query.checker.EnvironmentPairCount() : 0;
  const PairWindow env_window{
      env_refresh_cursor_,
      DerivedPairBudget(env_total, options_.collision_env_pair_budget, period),
      env_total};
  const int self_total =
      query.enable_self_collision ? query.checker.SelfPairCount() : 0;
  const bool self_round_robin =
      self_total > 0 && options_.collision_self_round_robin;
  PairWindow self_window{self_refresh_cursor_, 0, self_total};
  PairQueryTally tally;
  bool did_refresh = false;

  bool env_cycle_complete = env_total == 0;
  if (env_window.count > 0) {
    env_cycle_complete = RefreshEnvironmentWindow(query, env_window, &tally);
    did_refresh = true;
  }
  bool self_cycle_complete = true;
  if (self_round_robin) {
    self_window.count = DerivedPairBudget(
        self_total, options_.collision_self_pair_budget, period);
    self_cycle_complete = RefreshSelfWindow(query, self_window, &tally);
    did_refresh = true;
  } else if (self_total > 0) {
    self_cycle_complete = step_index_ % period == 0;
    if (self_cycle_complete) {
      self_window.count = self_total;
      RefreshAllSelfPairs(query, self_total, &tally);
      did_refresh = true;
    }
  }
  if (RefreshChangedAttachmentPairs(query, env_window, self_window, &tally)) {
    did_refresh = true;
  }

  last_collision_refresh_cycle_complete_ =
      env_cycle_complete && self_cycle_complete;
  cached_rows_ = PackCachedRows(query, tally);
  return did_refresh;
}

bool PegController::RefreshEnvironmentWindow(const CollisionQuery &query,
                                             const PairWindow &window,
                                             PairQueryTally *tally) {
  const std::vector<int> env_indices =
      SelectEnvironmentPairs(query.checker, window);
  const int obstacle_count = query.checker.obstacle_count();
  for (const int pair_index : env_indices) {
    collision_row_cache_.erase(
        {0, pair_index / obstacle_count, pair_index % obstacle_count});
  }
  const FclCollisionRows env_rows = query.RowsForPairIndices(env_indices, {});
  StoreRowsInCache(env_rows, step_index_);
  tally->AddEnvironment(env_rows);
  last_env_pairs_refreshed_ = env_rows.env_candidate_pairs;
  env_refresh_cursor_ = (env_refresh_cursor_ + window.count) % window.total;
  return WindowWrapsCycle(window.start, window.count, window.total);
}

bool PegController::RefreshSelfWindow(const CollisionQuery &query,
                                      const PairWindow &window,
                                      PairQueryTally *tally) {
  const std::vector<int> self_indices = SelectSelfPairs(query.checker, window);
  for (const int schedule_index : self_indices) {
    for (const auto &key :
         query.checker.SelfPairGeometryKeysForWindow(schedule_index, 1)) {
      collision_row_cache_.erase({1, key.first, key.second});
    }
  }
  const FclCollisionRows self_rows = query.RowsForPairIndices({}, self_indices);
  StoreRowsInCache(self_rows, step_index_);
  tally->AddSelf(self_rows);
  last_self_pairs_refreshed_ = self_rows.self_candidate_pairs;
  self_refresh_cursor_ = (self_refresh_cursor_ + window.count) % window.total;
  return WindowWrapsCycle(window.start, window.count, window.total);
}

void PegController::RefreshAllSelfPairs(const CollisionQuery &query,
                                        const int self_total,
                                        PairQueryTally *tally) {
  for (auto it = collision_row_cache_.begin();
       it != collision_row_cache_.end();) {
    if (it->first.is_self_collision) {
      it = collision_row_cache_.erase(it);
    } else {
      ++it;
    }
  }
  const FclCollisionRows self_rows =
      query.checker.ComputeGeometryRowsForPairWindow(
          query.chain, query.q, query.env_influence_distance,
          query.env_min_distance, query.self_influence_distance,
          query.self_min_distance, query.cbf_alpha, false, true, 0, 0, 0,
          self_total);
  StoreRowsInCache(self_rows, step_index_);
  tally->AddSelf(self_rows);
  last_self_pairs_refreshed_ = self_rows.self_candidate_pairs;
}

bool PegController::RefreshChangedAttachmentPairs(
    const CollisionQuery &query, const PairWindow &env_window,
    const PairWindow &self_window, PairQueryTally *tally) {
  if (changed_attachment_geometries_.empty()) {
    return false;
  }
  // Normal windows already queried their intersection with the changed
  // geometries. Query the remainder once, without advancing either cursor
  // or giving unrelated cached rows a new age. Erasure happened before any
  // queries, so pairs that left the influence band stay absent.
  const std::vector<int> env_indices =
      ChangedEnvironmentPairs(query, env_window);
  const std::vector<int> self_indices = ChangedSelfPairs(query, self_window);
  if (env_indices.empty() && self_indices.empty()) {
    return false;
  }
  const FclCollisionRows attachment_rows =
      query.RowsForPairIndices(env_indices, self_indices);
  StoreRowsInCache(attachment_rows, step_index_);
  tally->AddEnvironment(attachment_rows);
  tally->AddSelf(attachment_rows);
  last_env_pairs_refreshed_ += attachment_rows.env_candidate_pairs;
  last_self_pairs_refreshed_ += attachment_rows.self_candidate_pairs;
  return true;
}

std::vector<std::pair<double, int>>
PegController::RankedEnvironmentPairs(const int obstacle_count) const {
  std::vector<std::pair<double, int>> ranked;
  for (const auto &[key, row] : collision_row_cache_) {
    if (key.is_self_collision != 0 || key.robot_index < 0 ||
        key.obstacle_index < 0 || step_index_ <= row.last_refreshed_step) {
      continue;
    }
    ranked.emplace_back(row.distance - row.d_min,
                        key.robot_index * obstacle_count + key.obstacle_index);
  }
  std::sort(ranked.begin(), ranked.end(),
            [](const auto &left, const auto &right) {
              return left.first < right.first;
            });
  return ranked;
}

std::vector<std::pair<double, std::pair<int, int>>>
PegController::RankedSelfPairs() const {
  std::vector<std::pair<double, std::pair<int, int>>> ranked;
  for (const auto &[key, row] : collision_row_cache_) {
    if (key.is_self_collision != 1 || step_index_ <= row.last_refreshed_step) {
      continue;
    }
    ranked.emplace_back(row.distance - row.d_min,
                        std::minmax(key.robot_index, key.obstacle_index));
  }
  std::sort(ranked.begin(), ranked.end(),
            [](const auto &left, const auto &right) {
              return left.first < right.first;
            });
  return ranked;
}

// The closest previously cached pairs take a quarter of the budget; the
// cyclic window fills the remainder without repeating a priority pair.
std::vector<int> PegController::SelectEnvironmentPairs(
    const PrimitiveFclCollisionChecker &collision_checker,
    const PairWindow &window) const {
  const int budget = window.count;
  const int priority_budget = PriorityPairBudget(budget);
  const auto ranked = RankedEnvironmentPairs(collision_checker.obstacle_count());
  std::vector<int> env_indices;
  std::set<int> selected;
  for (int index = 0; index < static_cast<int>(ranked.size()) &&
                      static_cast<int>(env_indices.size()) < priority_budget;
       ++index) {
    const int pair_index = ranked[index].second;
    env_indices.push_back(pair_index);
    selected.insert(pair_index);
  }
  for (int offset = 0;
       offset < budget && static_cast<int>(env_indices.size()) < budget;
       ++offset) {
    const int pair_index = static_cast<int>(
        (static_cast<std::int64_t>(window.start) + offset) % window.total);
    if (selected.insert(pair_index).second) {
      env_indices.push_back(pair_index);
    }
  }
  return env_indices;
}

std::vector<int> PegController::SelectSelfPairs(
    const PrimitiveFclCollisionChecker &collision_checker,
    const PairWindow &window) const {
  const int budget = window.count;
  const int priority_budget = PriorityPairBudget(budget);
  const auto ranked = RankedSelfPairs();
  std::vector<int> self_indices;
  std::set<std::pair<int, int>> priority_keys;
  for (int index = 0; index < static_cast<int>(ranked.size()) &&
                      static_cast<int>(self_indices.size()) < priority_budget;
       ++index) {
    if (priority_keys.insert(ranked[index].second).second) {
      AppendSelfScheduleIndex(collision_checker, window.total,
                              ranked[index].second, &self_indices);
    }
  }
  const auto normal_keys =
      collision_checker.SelfPairGeometryKeysForWindow(window.start, budget);
  for (int normal_index = 0;
       normal_index < static_cast<int>(normal_keys.size()) &&
       static_cast<int>(self_indices.size()) < budget;
       ++normal_index) {
    const auto &key = normal_keys[normal_index];
    if (priority_keys.count(key) == 0u) {
      AppendSelfScheduleIndex(collision_checker, window.total, key,
                              &self_indices);
    }
  }
  return self_indices;
}

std::vector<int>
PegController::ChangedEnvironmentPairs(const CollisionQuery &query,
                                       const PairWindow &window) const {
  std::vector<int> env_indices;
  if (!query.enable_env_collision) {
    return env_indices;
  }
  const int obstacles = query.checker.obstacle_count();
  for (const int geometry : changed_attachment_geometries_) {
    for (int obstacle = 0; obstacle < obstacles; ++obstacle) {
      const int index = geometry * obstacles + obstacle;
      if (!WindowContainsIndex(index, window.start, window.count,
                               window.total)) {
        env_indices.push_back(index);
      }
    }
  }
  return env_indices;
}

std::vector<int>
PegController::ChangedSelfPairs(const CollisionQuery &query,
                                const PairWindow &window) const {
  std::vector<int> self_indices;
  if (!query.enable_self_collision) {
    return self_indices;
  }
  for (const int index : query.checker.SelfPairIndicesForGeometries(
           changed_attachment_geometries_)) {
    if (!WindowContainsIndex(index, window.start, window.count,
                             window.total)) {
      self_indices.push_back(index);
    }
  }
  return self_indices;
}

PegSolveResult PegController::Solve(
    KinematicChain &chain, PrimitiveFclCollisionChecker &collision_checker,
    const Eigen::Ref<const Eigen::VectorXd> &q,
    const Eigen::Ref<const Eigen::VectorXd> &q_dot,
    const Eigen::Ref<const Eigen::VectorXd> &twist,
    const double env_influence_distance, const double env_min_distance,
    const double self_influence_distance, const double self_min_distance,
    const double cbf_alpha, const bool enable_env_collision,
    const bool enable_self_collision) {
  ValidateVector(q, "joint vector size does not match controller DOF");
  ValidateVector(q_dot, "joint velocity size does not match controller DOF");
  if (twist.size() != 6) {
    ThrowInvalidDimensions("twist must have shape (6,)");
  }

  const Eigen::MatrixXd jacobian = chain.Jacobian(q);
  ComputeVelocityBounds(q, q_dot);
  const bool primary_converged = SolvePrimaryQp(jacobian, twist, q);

  return SolveWithNominalVelocity(
      chain, collision_checker, q, q_dot, primary_velocity_, twist,
      primary_converged, env_influence_distance, env_min_distance,
      self_influence_distance, self_min_distance, cbf_alpha,
      enable_env_collision, enable_self_collision);
}

PegSolveResult PegController::SolveJointVelocityCommand(
    KinematicChain &chain, PrimitiveFclCollisionChecker &collision_checker,
    const Eigen::Ref<const Eigen::VectorXd> &q,
    const Eigen::Ref<const Eigen::VectorXd> &q_dot,
    const Eigen::Ref<const Eigen::VectorXd> &joint_velocity,
    const double env_influence_distance, const double env_min_distance,
    const double self_influence_distance, const double self_min_distance,
    const double cbf_alpha, const bool enable_env_collision,
    const bool enable_self_collision) {
  ValidateVector(q, "joint vector size does not match controller DOF");
  ValidateVector(q_dot, "joint velocity size does not match controller DOF");
  ValidateVector(joint_velocity,
                 "joint command size does not match controller DOF");
  if (!joint_velocity.allFinite()) {
    throw std::invalid_argument("joint velocity command must be finite");
  }

  const Eigen::MatrixXd jacobian = chain.Jacobian(q);
  const Eigen::VectorXd task_twist = jacobian * joint_velocity;
  ComputeVelocityBounds(q, q_dot);

  bool primary_converged = true;
  if (options_.joint_velocity_processing_mode == "twist_round_trip") {
    primary_converged = SolvePrimaryQp(jacobian, task_twist, q);
  } else {
    primary_velocity_ = joint_velocity;
  }

  return SolveWithNominalVelocity(
      chain, collision_checker, q, q_dot, primary_velocity_, task_twist,
      primary_converged, env_influence_distance, env_min_distance,
      self_influence_distance, self_min_distance, cbf_alpha,
      enable_env_collision, enable_self_collision);
}

PegSolveResult PegController::SolveWithNominalVelocity(
    KinematicChain &chain, PrimitiveFclCollisionChecker &collision_checker,
    const Eigen::Ref<const Eigen::VectorXd> &q,
    const Eigen::Ref<const Eigen::VectorXd> &q_dot,
    const Eigen::Ref<const Eigen::VectorXd> &nominal_velocity,
    const Eigen::Ref<const Eigen::VectorXd> &task_twist,
    const bool primary_converged, const double env_influence_distance,
    const double env_min_distance, const double self_influence_distance,
    const double self_min_distance, const double cbf_alpha,
    const bool enable_env_collision, const bool enable_self_collision) {
  ValidateVector(q, "joint vector size does not match controller DOF");
  ValidateVector(q_dot, "joint velocity size does not match controller DOF");
  ValidateVector(nominal_velocity,
                 "nominal velocity size does not match controller DOF");
  if (task_twist.size() != 6) {
    ThrowInvalidDimensions("task twist must have shape (6,)");
  }
  primary_velocity_ = nominal_velocity;

  SyncCollisionTopology(collision_checker);
  const std::uint64_t pose_revision = collision_checker.pose_revision();
  std::vector<std::uint64_t> pose_revisions;
  changed_attachment_geometries_.clear();
  if (pose_revision != last_collision_pose_revision_) {
    pose_revisions = collision_checker.robot_pose_revisions();
    InvalidateMovedGeometryRows(pose_revisions);
  }

  const CollisionQuery query{chain,
                             collision_checker,
                             q,
                             env_influence_distance,
                             env_min_distance,
                             self_influence_distance,
                             self_min_distance,
                             cbf_alpha,
                             enable_env_collision,
                             enable_self_collision};
  bool rows_refreshed = false;
  const FclCollisionRows &collision_rows = RowsForStep(query, &rows_refreshed);
  const FclCollisionRows esdf_rows = UpdateEsdfRows(query);
  // collision_rows aliases cached_rows_; the merge completes before assignment.
  cached_rows_ = MergeRows(collision_rows, esdf_rows);
  const FclCollisionRows &rows = cached_rows_;
  // A failed row query must not acknowledge motion and skip its next refresh.
  if (pose_revision != last_collision_pose_revision_) {
    last_robot_pose_revisions_ = std::move(pose_revisions);
    last_collision_pose_revision_ = pose_revision;
  }

  const CbfSafetyFilterResult cbf_result = FilterVelocity(rows);
  previous_acceleration_.noalias() =
      (cbf_result.solution - q_dot) / std::max(options_.dt, 1e-12);

  PegSolveResult result;
  result.velocity = ScaleToJointSpeedLimit(cbf_result.solution,
                                           options_.joint_speed_limit);
  result.nominal_velocity = nominal_velocity;
  result.task_twist = task_twist;
  result.status = primary_converged ? "ok" : "primary_qp_max_iter";
  result.cbf_status = cbf_result.status;
  result.primary_converged = primary_converged;
  result.cbf_converged = cbf_result.converged;
  const Eigen::Index fcl_count =
      std::max<Eigen::Index>(0, rows.distances.size() - rows.esdf_count);
  if (fcl_count > 0 && rows.d_min.size() == rows.distances.size()) {
    result.min_clearance_margin =
        (rows.distances.head(fcl_count) - rows.d_min.head(fcl_count)).minCoeff();
    result.clearance_violation = result.min_clearance_margin < 0.0;
  } else if (fcl_count > 0) {
    const double fallback_min = std::max(env_min_distance, self_min_distance);
    result.min_clearance_margin =
        rows.distances.head(fcl_count).minCoeff() - fallback_min;
    result.clearance_violation = result.min_clearance_margin < 0.0;
  }
  result.escape_velocity_valid = cbf_result.escape_velocity_valid;
  FillCollisionDiagnostics(rows, rows_refreshed, &result);
  return result;
}

void PegController::SyncCollisionTopology(
    const PrimitiveFclCollisionChecker &collision_checker) {
  const std::uint64_t topology_revision = collision_checker.topology_revision();
  if (last_collision_checker_ == &collision_checker &&
      last_collision_topology_revision_ == topology_revision) {
    return;
  }
  // Counts alone cannot detect replaced filters or reused geometry indices.
  ResetCollisionCache();
  last_collision_checker_ = &collision_checker;
  last_collision_topology_revision_ = topology_revision;
  last_collision_pose_revision_ = collision_checker.pose_revision();
  last_robot_pose_revisions_ = collision_checker.robot_pose_revisions();
}

void PegController::InvalidateMovedGeometryRows(
    const std::vector<std::uint64_t> &pose_revisions) {
  for (int index = 0; index < static_cast<int>(pose_revisions.size()); ++index) {
    if (pose_revisions[index] != last_robot_pose_revisions_[index]) {
      changed_attachment_geometries_.push_back(index);
    }
  }
  const auto changed = [this](int geometry) {
    return std::binary_search(changed_attachment_geometries_.begin(),
                              changed_attachment_geometries_.end(), geometry);
  };
  for (auto it = collision_row_cache_.begin();
       it != collision_row_cache_.end();) {
    const auto &key = it->first;
    if (changed(key.robot_index) ||
        (key.is_self_collision == 1 && changed(key.obstacle_index))) {
      it = collision_row_cache_.erase(it);
    } else {
      ++it;
    }
  }
  for (auto it = esdf_row_cache_.begin(); it != esdf_row_cache_.end();) {
    // Temporary packed vertex identity, matching ComputeEsdfCollisionRows.
    // S5 will replace the geometry * 1e6 + vertex encoding.
    if (changed(it->first.robot_index / 1000000)) {
      it = esdf_row_cache_.erase(it);
    } else {
      ++it;
    }
  }
  // Preserve identity-based ESDF admission and the sampling cursor. Erase
  // only pose-dependent witnesses; a newly sampled admitted vertex must
  // not wait another two generations just because its attachment moved.
}

FclCollisionRows PegController::UpdateEsdfRows(const CollisionQuery &query) {
  const FclCollisionRows esdf_sample_rows =
      esdf_buffer_
          ? ComputeEsdfCollisionRows(
                query.chain, query.q, query.checker, *esdf_buffer_,
                options_.esdf_influence_distance, options_.esdf_min_distance,
                query.cbf_alpha, options_.esdf_max_witnesses,
                options_.esdf_vertex_query_budget, esdf_vertex_cursor_,
                options_.esdf_priority_witnesses_per_link)
          : FclCollisionRows();
  if (esdf_buffer_) {
    AdmitEsdfSamples(esdf_sample_rows);
  }
  FclCollisionRows esdf_rows = PackEsdfRows(
      query.chain.num_dof(), step_index_, esdf_sample_rows.source_generation, query.checker);
  if (esdf_buffer_ && options_.esdf_vertex_query_budget > 0) {
    esdf_vertex_cursor_ += options_.esdf_vertex_query_budget;
  }
  return esdf_rows;
}

// ESDF rows contain pose-dependent points and Jacobians. Keep only rows
// sampled from the current joint state. Preserve admitted rows across
// budgeted sampling cycles; generation age removes rows that stop being
// observed for long enough.
void PegController::AdmitEsdfSamples(const FclCollisionRows &samples) {
  if (samples.distances.size() != 0) {
    esdf_empty_sample_streak_ = 0;
    StoreEsdfRowsInCache(samples, step_index_);
    return;
  }
  ++esdf_empty_sample_streak_;
  if (esdf_empty_sample_streak_ >= options_.esdf_empty_clear_samples) {
    esdf_row_cache_.clear();
    esdf_persistence_.clear();
  }
}

CbfSafetyFilterResult
PegController::FilterVelocity(const FclCollisionRows &rows) {
  if (options_.safety_filter_enabled) {
    return cbf_filter_.SolveWithVelocityBounds(
        primary_velocity_, rows.gradients, rows.distances, rows.d_min,
        rows.alpha, velocity_lower_, velocity_upper_);
  }
  CbfSafetyFilterResult cbf_result;
  cbf_result.solution = primary_velocity_;
  cbf_result.status = "disabled";
  cbf_result.active_constraints = rows.distances.size();
  cbf_result.converged = true;
  cbf_result.escape_velocity_valid = primary_velocity_.allFinite();
  return cbf_result;
}

void PegController::FillCollisionDiagnostics(const FclCollisionRows &rows,
                                             const bool rows_refreshed,
                                             PegSolveResult *result) const {
  result->active_constraints = rows.distances.size();
  result->min_collision_distance =
      rows.distances.size() > 0 ? rows.distances.minCoeff()
                                : std::numeric_limits<double>::infinity();
  const Eigen::Index esdf_begin = rows.distances.size() - rows.esdf_count;
  for (Eigen::Index index = 0; index < rows.distances.size(); ++index) {
    const double distance = rows.distances[index];
    if (index >= esdf_begin) {
      result->min_esdf_distance = std::min(result->min_esdf_distance, distance);
    } else if (index < rows.is_self_collision.size() && rows.is_self_collision[index] != 0) {
      result->min_self_distance = std::min(result->min_self_distance, distance);
    } else {
      result->min_env_distance = std::min(result->min_env_distance, distance);
    }
  }
  result->env_candidate_pairs = rows.env_candidate_pairs;
  result->env_exact_queries = rows.env_exact_queries;
  result->self_candidate_pairs = rows.self_candidate_pairs;
  result->self_exact_queries = rows.self_exact_queries;
  result->collision_rows_refreshed = rows_refreshed;
  result->env_pairs_refreshed = last_env_pairs_refreshed_;
  result->self_pairs_refreshed = last_self_pairs_refreshed_;
  result->max_collision_row_age = last_max_collision_row_age_;
  result->collision_max_row_age = options_.collision_max_row_age;
  result->cached_collision_rows = last_cached_collision_rows_;
  result->rows_dropped_for_age = last_rows_dropped_for_age_;
  result->esdf_rows_filtered_for_persistence =
      last_esdf_rows_filtered_for_persistence_;
  result->forced_age_refreshes = last_forced_age_refreshes_;
  result->collision_refresh_cycle_complete =
      last_collision_refresh_cycle_complete_;
}

} // namespace policy_execution_guardrails::intel_peg
