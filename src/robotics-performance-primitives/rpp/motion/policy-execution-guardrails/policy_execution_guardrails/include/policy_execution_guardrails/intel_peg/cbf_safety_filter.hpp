// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <string>

#include <Eigen/Core>

#include "policy_execution_guardrails/intel_peg/dense_qp.hpp"

namespace policy_execution_guardrails::intel_peg {

struct CbfSafetyFilterOptions {
  DenseQpOptions qp_options;
  int projection_threshold{3};
  int projection_iterations{100};
  double v_escape{0.1};
  double alpha_escape{2.0};
  double max_collision_avoidance_velocity{0.1};
};

struct CbfSafetyFilterResult {
  Eigen::VectorXd solution;
  std::string status;
  int active_constraints{0};
  int qp_iterations{0};
  bool converged{true};
  bool escape_velocity_valid{false};
};

class CbfSafetyFilter {
public:
  explicit CbfSafetyFilter(int num_dof, CbfSafetyFilterOptions options = {});

  const CbfSafetyFilterOptions &options() const { return options_; }
  void set_options(CbfSafetyFilterOptions options);

  CbfSafetyFilterResult
  Solve(const Eigen::Ref<const Eigen::VectorXd> &v_nominal,
        const Eigen::Ref<const Eigen::MatrixXd> &constraint_jacobians,
        const Eigen::Ref<const Eigen::VectorXd> &phi,
        const Eigen::Ref<const Eigen::VectorXd> &d_min,
        const Eigen::Ref<const Eigen::VectorXd> &alpha,
        const Eigen::Ref<const Eigen::VectorXd> &q,
        const Eigen::Ref<const Eigen::VectorXd> &q_min,
        const Eigen::Ref<const Eigen::VectorXd> &q_max,
        const Eigen::Ref<const Eigen::VectorXd> &v_max, double dt);

  CbfSafetyFilterResult SolveWithVelocityBounds(
      const Eigen::Ref<const Eigen::VectorXd> &v_nominal,
      const Eigen::Ref<const Eigen::MatrixXd> &constraint_jacobians,
      const Eigen::Ref<const Eigen::VectorXd> &phi,
      const Eigen::Ref<const Eigen::VectorXd> &d_min,
      const Eigen::Ref<const Eigen::VectorXd> &alpha,
      const Eigen::Ref<const Eigen::VectorXd> &velocity_lower,
      const Eigen::Ref<const Eigen::VectorXd> &velocity_upper);

private:
  void ValidateOptions() const;
  void
  ValidateInputs(const Eigen::Ref<const Eigen::VectorXd> &v_nominal,
                 const Eigen::Ref<const Eigen::MatrixXd> &constraint_jacobians,
                 const Eigen::Ref<const Eigen::VectorXd> &phi,
                 const Eigen::Ref<const Eigen::VectorXd> &d_min,
                 const Eigen::Ref<const Eigen::VectorXd> &alpha,
                 const Eigen::Ref<const Eigen::VectorXd> &q,
                 const Eigen::Ref<const Eigen::VectorXd> &q_min,
                 const Eigen::Ref<const Eigen::VectorXd> &q_max,
                 const Eigen::Ref<const Eigen::VectorXd> &v_max,
                 double dt) const;
  void ResizeConstraintWorkspace(int active_constraints);
  void ComputeVelocityBounds(const Eigen::Ref<const Eigen::VectorXd> &q,
                             const Eigen::Ref<const Eigen::VectorXd> &q_min,
                             const Eigen::Ref<const Eigen::VectorXd> &q_max,
                             const Eigen::Ref<const Eigen::VectorXd> &v_max,
                             double dt);
  void
  SetVelocityBounds(const Eigen::Ref<const Eigen::VectorXd> &velocity_lower,
                    const Eigen::Ref<const Eigen::VectorXd> &velocity_upper);
  void
  ComputeConstraintLowerBounds(const Eigen::Ref<const Eigen::VectorXd> &phi,
                               const Eigen::Ref<const Eigen::VectorXd> &d_min,
                               const Eigen::Ref<const Eigen::VectorXd> &alpha);
  void ApplyVelocityBounds(Eigen::VectorXd *velocity) const;
  CbfSafetyFilterResult SolveByProjection(
      const Eigen::Ref<const Eigen::VectorXd> &v_nominal,
      const Eigen::Ref<const Eigen::MatrixXd> &constraint_jacobians);
  CbfSafetyFilterResult
  SolveByDenseQp(const Eigen::Ref<const Eigen::VectorXd> &v_nominal,
                 const Eigen::Ref<const Eigen::MatrixXd> &constraint_jacobians);

  int num_dof_{0};
  CbfSafetyFilterOptions options_;
  DenseQpSolver qp_solver_;
  Eigen::VectorXd lower_bounds_;
  Eigen::VectorXd upper_bounds_;
  Eigen::VectorXd constraint_lower_bounds_;
  Eigen::VectorXd velocity_workspace_;
  Eigen::MatrixXd hessian_;
  Eigen::VectorXd gradient_;
  Eigen::MatrixXd qp_constraints_;
  Eigen::VectorXd qp_lower_;
  Eigen::VectorXd qp_upper_;
};

} // namespace policy_execution_guardrails::intel_peg