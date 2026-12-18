// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <Eigen/Core>

namespace policy_execution_guardrails::intel_peg {

enum class JointType {
  kFixed = 0,
  kRevolute = 1,
  kPrismatic = 2,
};

class KinematicChain {
public:
  KinematicChain(const Eigen::Ref<const Eigen::MatrixXd> &origin_transforms,
                 const Eigen::Ref<const Eigen::MatrixXd> &joint_axes,
                 const Eigen::Ref<const Eigen::VectorXi> &joint_types,
                 const Eigen::Ref<const Eigen::VectorXi> &actuated_indices,
                 const Eigen::Ref<const Eigen::VectorXi> &q_index_by_joint,
                 const Eigen::Ref<const Eigen::VectorXi> &mimic_driver_indices,
                 const Eigen::Ref<const Eigen::VectorXd> &mimic_multipliers,
                 const Eigen::Ref<const Eigen::VectorXd> &mimic_offsets);

  int num_joints() const { return num_joints_; }
  int num_dof() const { return num_dof_; }

  Eigen::Matrix4d FkMatrix(const Eigen::Ref<const Eigen::VectorXd> &q);
  Eigen::MatrixXd Jacobian(const Eigen::Ref<const Eigen::VectorXd> &q);
  Eigen::MatrixXd LinkTransforms(const Eigen::Ref<const Eigen::VectorXd> &q);
  Eigen::MatrixXd
  PositionJacobianAtPoint(const Eigen::Ref<const Eigen::VectorXd> &q,
                          int link_index,
                          const Eigen::Ref<const Eigen::Vector3d> &point_world);

private:
  void ValidateConstructorInputs(
      const Eigen::Ref<const Eigen::MatrixXd> &origin_transforms,
      const Eigen::Ref<const Eigen::MatrixXd> &joint_axes,
      const Eigen::Ref<const Eigen::VectorXi> &joint_types,
      const Eigen::Ref<const Eigen::VectorXi> &actuated_indices,
      const Eigen::Ref<const Eigen::VectorXi> &q_index_by_joint,
      const Eigen::Ref<const Eigen::VectorXi> &mimic_driver_indices,
      const Eigen::Ref<const Eigen::VectorXd> &mimic_multipliers,
      const Eigen::Ref<const Eigen::VectorXd> &mimic_offsets) const;
  void ValidateQ(const Eigen::Ref<const Eigen::VectorXd> &q) const;
  void ComputeIfNeeded(const Eigen::Ref<const Eigen::VectorXd> &q);
  void ExpandMimic(const Eigen::Ref<const Eigen::VectorXd> &q);
  Eigen::Matrix4d JointTransform(int joint_index, double q_value) const;
  static Eigen::Matrix3d Rodrigues(const Eigen::Vector3d &axis, double angle);
  static void StoreTransformRow(const Eigen::Matrix4d &transform,
                                Eigen::MatrixXd *storage, int row_index);

  int num_joints_{0};
  int num_dof_{0};
  Eigen::MatrixXd origin_transforms_; // num_joints x 16, row-major payload
  Eigen::MatrixXd joint_axes_;        // num_joints x 3
  Eigen::VectorXi joint_types_;
  Eigen::VectorXi actuated_indices_;
  Eigen::VectorXi q_index_by_joint_;
  Eigen::VectorXi mimic_driver_indices_;
  Eigen::VectorXd mimic_multipliers_;
  Eigen::VectorXd mimic_offsets_;

  Eigen::VectorXd q_expanded_;
  Eigen::VectorXd last_q_;
  bool cache_valid_{false};
  Eigen::Matrix<double, 4, 4, Eigen::RowMajor> identity4_;
  Eigen::MatrixXd chain_transforms_; // num_joints + 1 x 16
  Eigen::MatrixXd joint_transforms_; // num_joints x 16
  Eigen::MatrixXd jacobian_;
  Eigen::MatrixXd joint_axis_cache_;   // num_dof x 3
  Eigen::MatrixXd joint_origin_cache_; // num_dof x 3
  bool joint_cache_valid_{false};
};

} // namespace policy_execution_guardrails::intel_peg