// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "policy_execution_guardrails/intel_peg/cbf_safety_filter.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace policy_execution_guardrails::intel_peg {
namespace {

void ThrowInvalidDimensions(const char *message) {
  throw std::invalid_argument(message);
}

double ConstraintRhs(const double phi, const double d_min, const double alpha,
                     const CbfSafetyFilterOptions &options) {
  double rhs = 0.0;
  if (phi < d_min) {
    rhs = options.v_escape + options.alpha_escape * std::abs(d_min - phi);
  } else {
    rhs = -alpha * (phi - d_min);
  }
  const double cap = std::max(options.max_collision_avoidance_velocity, 0.0);
  if (cap > 0.0) {
    rhs = std::clamp(rhs, -cap, cap);
  }
  return rhs;
}

} // namespace

CbfSafetyFilter::CbfSafetyFilter(const int num_dof,
                                 CbfSafetyFilterOptions options)
    : num_dof_(num_dof), options_(options), qp_solver_(options.qp_options) {
  if (num_dof_ <= 0) {
    ThrowInvalidDimensions("CBF safety filter requires at least one DOF");
  }
  ValidateOptions();
  lower_bounds_ = Eigen::VectorXd::Zero(num_dof_);
  upper_bounds_ = Eigen::VectorXd::Zero(num_dof_);
  velocity_workspace_ = Eigen::VectorXd::Zero(num_dof_);
  hessian_ = 2.0 * Eigen::MatrixXd::Identity(num_dof_, num_dof_);
  gradient_ = Eigen::VectorXd::Zero(num_dof_);
}

void CbfSafetyFilter::set_options(CbfSafetyFilterOptions options) {
  options_ = options;
  ValidateOptions();
  qp_solver_.set_options(options_.qp_options);
}

void CbfSafetyFilter::ValidateOptions() const {
  if (options_.projection_threshold < 0) {
    ThrowInvalidDimensions("projection_threshold must be non-negative");
  }
  if (options_.projection_iterations <= 0) {
    ThrowInvalidDimensions("projection_iterations must be positive");
  }
}

void CbfSafetyFilter::ValidateInputs(
    const Eigen::Ref<const Eigen::VectorXd> &v_nominal,
    const Eigen::Ref<const Eigen::MatrixXd> &constraint_jacobians,
    const Eigen::Ref<const Eigen::VectorXd> &phi,
    const Eigen::Ref<const Eigen::VectorXd> &d_min,
    const Eigen::Ref<const Eigen::VectorXd> &alpha,
    const Eigen::Ref<const Eigen::VectorXd> &q,
    const Eigen::Ref<const Eigen::VectorXd> &q_min,
    const Eigen::Ref<const Eigen::VectorXd> &q_max,
    const Eigen::Ref<const Eigen::VectorXd> &v_max, const double dt) const {
  const int active_constraints = constraint_jacobians.rows();
  if (v_nominal.size() != num_dof_ || constraint_jacobians.cols() != num_dof_) {
    ThrowInvalidDimensions("CBF safety filter DOF dimensions do not match");
  }
  if (active_constraints < 0 || phi.size() != active_constraints ||
      d_min.size() != active_constraints ||
      alpha.size() != active_constraints) {
    ThrowInvalidDimensions(
        "CBF safety filter constraint metadata dimensions do not match");
  }
  if (q.size() != num_dof_ || q_min.size() != num_dof_ ||
      q_max.size() != num_dof_ || v_max.size() != num_dof_) {
    ThrowInvalidDimensions("CBF safety filter bound dimensions do not match");
  }
  if (!(dt > 0.0)) {
    ThrowInvalidDimensions("CBF safety filter dt must be positive");
  }
}

void CbfSafetyFilter::ResizeConstraintWorkspace(const int active_constraints) {
  if (constraint_lower_bounds_.size() != active_constraints) {
    constraint_lower_bounds_ = Eigen::VectorXd::Zero(active_constraints);
  }
  const int qp_rows = active_constraints + num_dof_;
  if (qp_constraints_.rows() != qp_rows || qp_constraints_.cols() != num_dof_) {
    qp_constraints_ = Eigen::MatrixXd::Zero(qp_rows, num_dof_);
    qp_lower_ = Eigen::VectorXd::Zero(qp_rows);
    qp_upper_ = Eigen::VectorXd::Zero(qp_rows);
  }
}

void CbfSafetyFilter::ComputeVelocityBounds(
    const Eigen::Ref<const Eigen::VectorXd> &q,
    const Eigen::Ref<const Eigen::VectorXd> &q_min,
    const Eigen::Ref<const Eigen::VectorXd> &q_max,
    const Eigen::Ref<const Eigen::VectorXd> &v_max, const double dt) {
  for (int i = 0; i < num_dof_; ++i) {
    const double pos_lb = (q_min[i] - q[i]) / dt;
    const double pos_ub = (q_max[i] - q[i]) / dt;
    lower_bounds_[i] = std::max(-v_max[i], pos_lb);
    upper_bounds_[i] = std::min(v_max[i], pos_ub);
    if (lower_bounds_[i] > upper_bounds_[i]) {
      const double midpoint = 0.5 * (lower_bounds_[i] + upper_bounds_[i]);
      lower_bounds_[i] = midpoint;
      upper_bounds_[i] = midpoint;
    }
  }
}

void CbfSafetyFilter::SetVelocityBounds(
    const Eigen::Ref<const Eigen::VectorXd> &velocity_lower,
    const Eigen::Ref<const Eigen::VectorXd> &velocity_upper) {
  if (velocity_lower.size() != num_dof_ || velocity_upper.size() != num_dof_) {
    ThrowInvalidDimensions("CBF velocity bound dimensions do not match");
  }
  lower_bounds_ = velocity_lower;
  upper_bounds_ = velocity_upper;
  for (int i = 0; i < num_dof_; ++i) {
    if (lower_bounds_[i] > upper_bounds_[i]) {
      const double midpoint = 0.5 * (lower_bounds_[i] + upper_bounds_[i]);
      lower_bounds_[i] = midpoint;
      upper_bounds_[i] = midpoint;
    }
  }
}

void CbfSafetyFilter::ComputeConstraintLowerBounds(
    const Eigen::Ref<const Eigen::VectorXd> &phi,
    const Eigen::Ref<const Eigen::VectorXd> &d_min,
    const Eigen::Ref<const Eigen::VectorXd> &alpha) {
  for (int i = 0; i < phi.size(); ++i) {
    constraint_lower_bounds_[i] =
        ConstraintRhs(phi[i], d_min[i], alpha[i], options_);
  }
}

void CbfSafetyFilter::ApplyVelocityBounds(Eigen::VectorXd *velocity) const {
  if (velocity == nullptr) {
    throw std::invalid_argument("velocity must not be null");
  }
  for (int i = 0; i < velocity->size(); ++i) {
    (*velocity)[i] =
        std::min(std::max((*velocity)[i], lower_bounds_[i]), upper_bounds_[i]);
  }
}

CbfSafetyFilterResult CbfSafetyFilter::SolveByProjection(
    const Eigen::Ref<const Eigen::VectorXd> &v_nominal,
    const Eigen::Ref<const Eigen::MatrixXd> &constraint_jacobians) {
  velocity_workspace_ = v_nominal;
  for (int iteration = 0; iteration < options_.projection_iterations;
       ++iteration) {
    int most_violated_row = -1;
    double largest_normalized_violation = 0.0;
    for (int row = 0; row < constraint_jacobians.rows(); ++row) {
      const double rhs = constraint_lower_bounds_[row];
      const double current =
          constraint_jacobians.row(row).dot(velocity_workspace_);
      const double row_norm_squared =
          constraint_jacobians.row(row).squaredNorm();
      if (current < rhs && row_norm_squared > 1e-12) {
        const double normalized_violation =
            (rhs - current) / std::sqrt(row_norm_squared);
        if (normalized_violation > largest_normalized_violation) {
          largest_normalized_violation = normalized_violation;
          most_violated_row = row;
        }
      }
    }
    if (most_violated_row < 0) {
      break;
    }
    const double current =
        constraint_jacobians.row(most_violated_row).dot(velocity_workspace_);
    const double row_norm_squared =
        constraint_jacobians.row(most_violated_row).squaredNorm();
    velocity_workspace_.noalias() +=
        ((constraint_lower_bounds_[most_violated_row] - current) /
         row_norm_squared) *
        constraint_jacobians.row(most_violated_row).transpose();
    ApplyVelocityBounds(&velocity_workspace_);
  }

  CbfSafetyFilterResult result;
  result.solution = velocity_workspace_;
  result.status = "projection";
  result.active_constraints = constraint_jacobians.rows();
  result.converged = true;
  for (int row = 0; row < constraint_jacobians.rows(); ++row) {
    if (constraint_jacobians.row(row).dot(result.solution) + 1e-6 <
        constraint_lower_bounds_[row]) {
      result.converged = false;
      break;
    }
  }
  result.escape_velocity_valid =
      result.converged && result.solution.allFinite();
  return result;
}

CbfSafetyFilterResult CbfSafetyFilter::SolveByDenseQp(
    const Eigen::Ref<const Eigen::VectorXd> &v_nominal,
    const Eigen::Ref<const Eigen::MatrixXd> &constraint_jacobians) {
  const int active_constraints = constraint_jacobians.rows();
  gradient_.noalias() = -2.0 * v_nominal;

  qp_constraints_.topRows(active_constraints) = constraint_jacobians;
  qp_lower_.head(active_constraints) = constraint_lower_bounds_;
  qp_upper_.head(active_constraints)
      .setConstant(std::numeric_limits<double>::infinity());

  qp_constraints_.bottomRows(num_dof_).setIdentity();
  qp_lower_.tail(num_dof_) = lower_bounds_;
  qp_upper_.tail(num_dof_) = upper_bounds_;

  const DenseQpResult qp_result = qp_solver_.Solve(
      hessian_, gradient_, qp_constraints_, qp_lower_, qp_upper_);
  velocity_workspace_ = qp_result.solution;
  ApplyVelocityBounds(&velocity_workspace_);

  if (!qp_result.converged) {
    const CbfSafetyFilterResult projection_result =
        SolveByProjection(v_nominal, constraint_jacobians);
    if (projection_result.converged) {
      CbfSafetyFilterResult result = projection_result;
      result.status = "projection_fallback";
      result.qp_iterations = qp_result.iterations;
      // A converged projection is a bounded, constraint-satisfying recovery
      // command even though the dense QP exhausted its iteration budget.
      result.escape_velocity_valid = result.solution.allFinite();
      return result;
    }
    CbfSafetyFilterResult result = projection_result;
    result.status = "projection_escape";
    result.qp_iterations = qp_result.iterations;
    result.escape_velocity_valid = result.solution.allFinite();
    return result;
  }

  CbfSafetyFilterResult result;
  result.solution = velocity_workspace_;
  result.status =
      qp_result.converged ? "eigen_dense_optimal" : "eigen_dense_max_iter";
  result.active_constraints = active_constraints;
  result.qp_iterations = qp_result.iterations;
  result.converged = qp_result.converged;
  result.escape_velocity_valid = result.solution.allFinite();
  return result;
}

CbfSafetyFilterResult CbfSafetyFilter::Solve(
    const Eigen::Ref<const Eigen::VectorXd> &v_nominal,
    const Eigen::Ref<const Eigen::MatrixXd> &constraint_jacobians,
    const Eigen::Ref<const Eigen::VectorXd> &phi,
    const Eigen::Ref<const Eigen::VectorXd> &d_min,
    const Eigen::Ref<const Eigen::VectorXd> &alpha,
    const Eigen::Ref<const Eigen::VectorXd> &q,
    const Eigen::Ref<const Eigen::VectorXd> &q_min,
    const Eigen::Ref<const Eigen::VectorXd> &q_max,
    const Eigen::Ref<const Eigen::VectorXd> &v_max, const double dt) {
  ValidateInputs(v_nominal, constraint_jacobians, phi, d_min, alpha, q, q_min,
                 q_max, v_max, dt);
  const int active_constraints = constraint_jacobians.rows();
  if (active_constraints == 0) {
    CbfSafetyFilterResult result;
    result.solution = v_nominal;
    result.status = "skipped";
    result.active_constraints = 0;
    result.converged = true;
    return result;
  }

  ResizeConstraintWorkspace(active_constraints);
  ComputeVelocityBounds(q, q_min, q_max, v_max, dt);
  ComputeConstraintLowerBounds(phi, d_min, alpha);

  if (active_constraints <= options_.projection_threshold) {
    return SolveByProjection(v_nominal, constraint_jacobians);
  }
  return SolveByDenseQp(v_nominal, constraint_jacobians);
}

CbfSafetyFilterResult CbfSafetyFilter::SolveWithVelocityBounds(
    const Eigen::Ref<const Eigen::VectorXd> &v_nominal,
    const Eigen::Ref<const Eigen::MatrixXd> &constraint_jacobians,
    const Eigen::Ref<const Eigen::VectorXd> &phi,
    const Eigen::Ref<const Eigen::VectorXd> &d_min,
    const Eigen::Ref<const Eigen::VectorXd> &alpha,
    const Eigen::Ref<const Eigen::VectorXd> &velocity_lower,
    const Eigen::Ref<const Eigen::VectorXd> &velocity_upper) {
  const int active_constraints = constraint_jacobians.rows();
  if (v_nominal.size() != num_dof_ || constraint_jacobians.cols() != num_dof_) {
    ThrowInvalidDimensions("CBF safety filter DOF dimensions do not match");
  }
  if (active_constraints < 0 || phi.size() != active_constraints ||
      d_min.size() != active_constraints ||
      alpha.size() != active_constraints) {
    ThrowInvalidDimensions(
        "CBF safety filter constraint metadata dimensions do not match");
  }

  SetVelocityBounds(velocity_lower, velocity_upper);
  if (active_constraints == 0) {
    velocity_workspace_ = v_nominal;
    ApplyVelocityBounds(&velocity_workspace_);
    CbfSafetyFilterResult result;
    result.solution = velocity_workspace_;
    result.status = "skipped";
    result.active_constraints = 0;
    result.converged = true;
    return result;
  }

  ResizeConstraintWorkspace(active_constraints);
  ComputeConstraintLowerBounds(phi, d_min, alpha);
  if (active_constraints <= options_.projection_threshold) {
    return SolveByProjection(v_nominal, constraint_jacobians);
  }
  return SolveByDenseQp(v_nominal, constraint_jacobians);
}

} // namespace policy_execution_guardrails::intel_peg