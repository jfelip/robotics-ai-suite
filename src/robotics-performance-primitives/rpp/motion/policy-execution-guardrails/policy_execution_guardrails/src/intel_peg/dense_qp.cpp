// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "policy_execution_guardrails/intel_peg/dense_qp.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace policy_execution_guardrails::intel_peg {
namespace {

void ProjectIntoBounds(const Eigen::Ref<const Eigen::VectorXd> &value,
                       const Eigen::Ref<const Eigen::VectorXd> &lower,
                       const Eigen::Ref<const Eigen::VectorXd> &upper,
                       Eigen::VectorXd *projection) {
  if (projection == nullptr) {
    throw std::invalid_argument("projection must not be null");
  }
  projection->resize(value.size());
  for (int i = 0; i < value.size(); ++i) {
    double clipped = value[i];
    if (std::isfinite(lower[i])) {
      clipped = std::max(clipped, lower[i]);
    }
    if (std::isfinite(upper[i])) {
      clipped = std::min(clipped, upper[i]);
    }
    (*projection)[i] = clipped;
  }
}

void ThrowInvalidDimensions(const char *message) {
  throw std::invalid_argument(message);
}

} // namespace

DenseQpSolver::DenseQpSolver(DenseQpOptions options) : options_(options) {}

void DenseQpSolver::ResizeIfNeeded(const int num_variables,
                                   const int num_constraints) {
  if (num_variables <= 0) {
    ThrowInvalidDimensions("dense QP requires at least one variable");
  }
  if (num_constraints < 0) {
    ThrowInvalidDimensions("dense QP constraint count must be non-negative");
  }
  if (x_.size() != num_variables) {
    x_ = Eigen::VectorXd::Zero(num_variables);
    rhs_ = Eigen::VectorXd::Zero(num_variables);
    kkt_ = Eigen::MatrixXd::Zero(num_variables, num_variables);
  }
  if (z_.size() != num_constraints) {
    z_ = Eigen::VectorXd::Zero(num_constraints);
    scaled_dual_ = Eigen::VectorXd::Zero(num_constraints);
    z_previous_ = Eigen::VectorXd::Zero(num_constraints);
    ax_ = Eigen::VectorXd::Zero(num_constraints);
  }
}

void DenseQpSolver::ValidateInputs(
    const Eigen::Ref<const Eigen::MatrixXd> &hessian,
    const Eigen::Ref<const Eigen::VectorXd> &gradient,
    const Eigen::Ref<const Eigen::MatrixXd> &constraints,
    const Eigen::Ref<const Eigen::VectorXd> &lower,
    const Eigen::Ref<const Eigen::VectorXd> &upper) const {
  const int num_variables = hessian.rows();
  const int num_constraints = constraints.rows();
  if (hessian.cols() != num_variables) {
    ThrowInvalidDimensions("dense QP hessian must be square");
  }
  if (gradient.size() != num_variables) {
    ThrowInvalidDimensions("dense QP gradient size does not match hessian");
  }
  if (constraints.cols() != num_variables) {
    ThrowInvalidDimensions(
        "dense QP constraint column count does not match hessian");
  }
  if (lower.size() != num_constraints || upper.size() != num_constraints) {
    ThrowInvalidDimensions("dense QP bounds size does not match constraints");
  }
  if (options_.max_iterations <= 0) {
    ThrowInvalidDimensions("dense QP max_iterations must be positive");
  }
  if (!(options_.rho > 0.0) || !(options_.sigma > 0.0)) {
    ThrowInvalidDimensions("dense QP rho and sigma must be positive");
  }
}

DenseQpResult
DenseQpSolver::Solve(const Eigen::Ref<const Eigen::MatrixXd> &hessian,
                     const Eigen::Ref<const Eigen::VectorXd> &gradient,
                     const Eigen::Ref<const Eigen::MatrixXd> &constraints,
                     const Eigen::Ref<const Eigen::VectorXd> &lower,
                     const Eigen::Ref<const Eigen::VectorXd> &upper) {
  ValidateInputs(hessian, gradient, constraints, lower, upper);
  const int num_variables = hessian.rows();
  const int num_constraints = constraints.rows();
  ResizeIfNeeded(num_variables, num_constraints);

  if (num_constraints == 0) {
    kkt_ = hessian;
    kkt_.diagonal().array() += options_.sigma;
    ldlt_.compute(kkt_);
    if (ldlt_.info() != Eigen::Success) {
      throw std::runtime_error("dense QP unconstrained factorization failed");
    }
    rhs_ = -gradient + options_.sigma * x_;
    x_ = ldlt_.solve(rhs_);
    DenseQpResult result;
    result.solution = x_;
    result.iterations = 1;
    result.primal_residual = 0.0;
    result.dual_residual = 0.0;
    result.converged = true;
    return result;
  }

  kkt_.noalias() =
      hessian + options_.rho * constraints.transpose() * constraints;
  kkt_.diagonal().array() += options_.sigma;
  ldlt_.compute(kkt_);
  if (ldlt_.info() != Eigen::Success) {
    throw std::runtime_error("dense QP constrained factorization failed");
  }

  DenseQpResult result;
  for (int iteration = 0; iteration < options_.max_iterations; ++iteration) {
    z_previous_ = z_;
    rhs_.noalias() =
        -gradient + options_.sigma * x_ +
        options_.rho * constraints.transpose() * (z_ - scaled_dual_);
    x_ = ldlt_.solve(rhs_);
    ax_.noalias() = constraints * x_;
    ProjectIntoBounds(ax_ + scaled_dual_, lower, upper, &z_);
    scaled_dual_ += ax_ - z_;

    const double primal_residual = (ax_ - z_).lpNorm<Eigen::Infinity>();
    const double dual_residual =
        (options_.rho * constraints.transpose() * (z_ - z_previous_))
            .lpNorm<Eigen::Infinity>();
    const double primal_scale =
        std::max(ax_.lpNorm<Eigen::Infinity>(), z_.lpNorm<Eigen::Infinity>());
    const double dual_scale =
        (options_.rho * constraints.transpose() * scaled_dual_)
            .lpNorm<Eigen::Infinity>();
    const double primal_tolerance =
        options_.eps_abs + options_.eps_rel * primal_scale;
    const double dual_tolerance =
        options_.eps_abs + options_.eps_rel * std::max(dual_scale, 1.0);

    result.iterations = iteration + 1;
    result.primal_residual = primal_residual;
    result.dual_residual = dual_residual;
    result.converged =
        primal_residual <= primal_tolerance && dual_residual <= dual_tolerance;
    if (result.converged) {
      break;
    }
  }
  result.solution = x_;
  return result;
}

} // namespace policy_execution_guardrails::intel_peg