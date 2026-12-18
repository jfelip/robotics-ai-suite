// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <limits>
#include <stdexcept>

#include <Eigen/Cholesky>
#include <Eigen/Core>

namespace policy_execution_guardrails::intel_peg {

struct DenseQpOptions {
  int max_iterations{24};
  double rho{1.0};
  double sigma{1e-6};
  double eps_abs{1e-4};
  double eps_rel{1e-4};
};

struct DenseQpResult {
  Eigen::VectorXd solution;
  int iterations{0};
  double primal_residual{std::numeric_limits<double>::infinity()};
  double dual_residual{std::numeric_limits<double>::infinity()};
  bool converged{false};
};

class DenseQpSolver {
public:
  explicit DenseQpSolver(DenseQpOptions options = {});

  const DenseQpOptions &options() const { return options_; }
  void set_options(DenseQpOptions options) { options_ = options; }

  DenseQpResult Solve(const Eigen::Ref<const Eigen::MatrixXd> &hessian,
                      const Eigen::Ref<const Eigen::VectorXd> &gradient,
                      const Eigen::Ref<const Eigen::MatrixXd> &constraints,
                      const Eigen::Ref<const Eigen::VectorXd> &lower,
                      const Eigen::Ref<const Eigen::VectorXd> &upper);

private:
  void ResizeIfNeeded(int num_variables, int num_constraints);
  void ValidateInputs(const Eigen::Ref<const Eigen::MatrixXd> &hessian,
                      const Eigen::Ref<const Eigen::VectorXd> &gradient,
                      const Eigen::Ref<const Eigen::MatrixXd> &constraints,
                      const Eigen::Ref<const Eigen::VectorXd> &lower,
                      const Eigen::Ref<const Eigen::VectorXd> &upper) const;

  DenseQpOptions options_;
  Eigen::VectorXd x_;
  Eigen::VectorXd z_;
  Eigen::VectorXd scaled_dual_;
  Eigen::VectorXd z_previous_;
  Eigen::VectorXd ax_;
  Eigen::VectorXd rhs_;
  Eigen::MatrixXd kkt_;
  Eigen::LDLT<Eigen::MatrixXd> ldlt_;
};

} // namespace policy_execution_guardrails::intel_peg