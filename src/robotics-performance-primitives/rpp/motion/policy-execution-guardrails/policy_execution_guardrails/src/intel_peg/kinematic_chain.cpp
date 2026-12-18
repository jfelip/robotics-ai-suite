// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "policy_execution_guardrails/intel_peg/kinematic_chain.hpp"

#include <Eigen/Geometry>

#include <cmath>
#include <stdexcept>

namespace policy_execution_guardrails::intel_peg {
namespace {

void ThrowInvalidDimensions(const char *message) {
  throw std::invalid_argument(message);
}

Eigen::Matrix4d TransformFromRow(const Eigen::Ref<const Eigen::MatrixXd> &rows,
                                 const int row_index) {
  Eigen::Matrix4d transform;
  for (int row = 0; row < 4; ++row) {
    for (int col = 0; col < 4; ++col) {
      transform(row, col) = rows(row_index, 4 * row + col);
    }
  }
  return transform;
}

Eigen::Matrix4d TransformFromStorage(const Eigen::MatrixXd &rows,
                                     const int row_index) {
  Eigen::Matrix4d transform;
  for (int row = 0; row < 4; ++row) {
    for (int col = 0; col < 4; ++col) {
      transform(row, col) = rows(row_index, 4 * row + col);
    }
  }
  return transform;
}

} // namespace

KinematicChain::KinematicChain(
    const Eigen::Ref<const Eigen::MatrixXd> &origin_transforms,
    const Eigen::Ref<const Eigen::MatrixXd> &joint_axes,
    const Eigen::Ref<const Eigen::VectorXi> &joint_types,
    const Eigen::Ref<const Eigen::VectorXi> &actuated_indices,
    const Eigen::Ref<const Eigen::VectorXi> &q_index_by_joint,
    const Eigen::Ref<const Eigen::VectorXi> &mimic_driver_indices,
    const Eigen::Ref<const Eigen::VectorXd> &mimic_multipliers,
    const Eigen::Ref<const Eigen::VectorXd> &mimic_offsets)
    : num_joints_(origin_transforms.rows()), num_dof_(actuated_indices.size()) {
  ValidateConstructorInputs(
      origin_transforms, joint_axes, joint_types, actuated_indices,
      q_index_by_joint, mimic_driver_indices, mimic_multipliers, mimic_offsets);
  origin_transforms_ = origin_transforms;
  joint_axes_ = joint_axes;
  joint_types_ = joint_types;
  actuated_indices_ = actuated_indices;
  q_index_by_joint_ = q_index_by_joint;
  mimic_driver_indices_ = mimic_driver_indices;
  mimic_multipliers_ = mimic_multipliers;
  mimic_offsets_ = mimic_offsets;

  q_expanded_ = Eigen::VectorXd::Zero(num_joints_);
  last_q_ = Eigen::VectorXd::Zero(num_dof_);
  identity4_.setIdentity();
  chain_transforms_ = Eigen::MatrixXd::Zero(num_joints_ + 1, 16);
  StoreTransformRow(identity4_, &chain_transforms_, 0);
  joint_transforms_ = Eigen::MatrixXd::Zero(num_joints_, 16);
  jacobian_ = Eigen::MatrixXd::Zero(6, num_dof_);
  joint_axis_cache_ = Eigen::MatrixXd::Zero(num_dof_, 3);
  joint_origin_cache_ = Eigen::MatrixXd::Zero(num_dof_, 3);
}

void KinematicChain::ValidateConstructorInputs(
    const Eigen::Ref<const Eigen::MatrixXd> &origin_transforms,
    const Eigen::Ref<const Eigen::MatrixXd> &joint_axes,
    const Eigen::Ref<const Eigen::VectorXi> &joint_types,
    const Eigen::Ref<const Eigen::VectorXi> &actuated_indices,
    const Eigen::Ref<const Eigen::VectorXi> &q_index_by_joint,
    const Eigen::Ref<const Eigen::VectorXi> &mimic_driver_indices,
    const Eigen::Ref<const Eigen::VectorXd> &mimic_multipliers,
    const Eigen::Ref<const Eigen::VectorXd> &mimic_offsets) const {
  const int num_joints = origin_transforms.rows();
  if (num_joints <= 0 || origin_transforms.cols() != 16) {
    ThrowInvalidDimensions(
        "origin_transforms must have shape (num_joints, 16)");
  }
  if (joint_axes.rows() != num_joints || joint_axes.cols() != 3 ||
      joint_types.size() != num_joints ||
      q_index_by_joint.size() != num_joints ||
      mimic_driver_indices.size() != num_joints ||
      mimic_multipliers.size() != num_joints ||
      mimic_offsets.size() != num_joints) {
    ThrowInvalidDimensions(
        "kinematic chain joint metadata dimensions do not match");
  }
  for (int i = 0; i < actuated_indices.size(); ++i) {
    if (actuated_indices[i] < 0 || actuated_indices[i] >= num_joints) {
      ThrowInvalidDimensions("actuated joint index out of range");
    }
  }
}

void KinematicChain::ValidateQ(
    const Eigen::Ref<const Eigen::VectorXd> &q) const {
  if (q.size() != num_dof_) {
    ThrowInvalidDimensions("joint vector size does not match native chain DOF");
  }
}

void KinematicChain::ExpandMimic(const Eigen::Ref<const Eigen::VectorXd> &q) {
  q_expanded_.setZero();
  for (int joint_index = 0; joint_index < num_joints_; ++joint_index) {
    const int q_index = q_index_by_joint_[joint_index];
    if (q_index >= 0) {
      q_expanded_[joint_index] = q[q_index];
    }
  }
  for (int joint_index = 0; joint_index < num_joints_; ++joint_index) {
    const int driver_index = mimic_driver_indices_[joint_index];
    if (driver_index >= 0) {
      q_expanded_[joint_index] =
          mimic_multipliers_[joint_index] * q_expanded_[driver_index] +
          mimic_offsets_[joint_index];
    }
  }
}

void KinematicChain::ComputeIfNeeded(
    const Eigen::Ref<const Eigen::VectorXd> &q) {
  ValidateQ(q);
  if (cache_valid_ && q.size() == last_q_.size() && q == last_q_) {
    return;
  }

  ExpandMimic(q);
  StoreTransformRow(identity4_, &chain_transforms_, 0);
  for (int joint_index = 0; joint_index < num_joints_; ++joint_index) {
    const Eigen::Matrix4d chain_transform =
        TransformFromStorage(chain_transforms_, joint_index);
    const Eigen::Matrix4d origin_transform =
        TransformFromRow(origin_transforms_, joint_index);
    const Eigen::Matrix4d joint_frame = chain_transform * origin_transform;
    const Eigen::Matrix4d joint_transform =
        JointTransform(joint_index, q_expanded_[joint_index]);
    StoreTransformRow(joint_frame, &joint_transforms_, joint_index);
    StoreTransformRow(joint_frame * joint_transform, &chain_transforms_,
                      joint_index + 1);
  }
  last_q_ = q;
  cache_valid_ = true;
  joint_cache_valid_ = false;
}

Eigen::Matrix4d KinematicChain::JointTransform(const int joint_index,
                                               const double q_value) const {
  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
  const auto joint_type = static_cast<JointType>(joint_types_[joint_index]);
  const Eigen::Vector3d axis = joint_axes_.row(joint_index).transpose();
  if (joint_type == JointType::kRevolute) {
    transform.block<3, 3>(0, 0) = Rodrigues(axis, q_value);
  } else if (joint_type == JointType::kPrismatic) {
    transform.block<3, 1>(0, 3) = axis * q_value;
  }
  return transform;
}

Eigen::Matrix3d KinematicChain::Rodrigues(const Eigen::Vector3d &axis,
                                          const double angle) {
  const double sa = std::sin(angle);
  const double ca = std::cos(angle);
  const double omc = 1.0 - ca;
  const double kx = axis[0];
  const double ky = axis[1];
  const double kz = axis[2];

  Eigen::Matrix3d rotation;
  rotation(0, 0) = ca + kx * kx * omc;
  rotation(0, 1) = kx * ky * omc - kz * sa;
  rotation(0, 2) = kx * kz * omc + ky * sa;
  rotation(1, 0) = ky * kx * omc + kz * sa;
  rotation(1, 1) = ca + ky * ky * omc;
  rotation(1, 2) = ky * kz * omc - kx * sa;
  rotation(2, 0) = kz * kx * omc - ky * sa;
  rotation(2, 1) = kz * ky * omc + kx * sa;
  rotation(2, 2) = ca + kz * kz * omc;
  return rotation;
}

void KinematicChain::StoreTransformRow(const Eigen::Matrix4d &transform,
                                       Eigen::MatrixXd *storage,
                                       const int row_index) {
  if (storage == nullptr || storage->cols() != 16 || row_index < 0 ||
      row_index >= storage->rows()) {
    ThrowInvalidDimensions("invalid transform storage row");
  }
  for (int r = 0; r < 4; ++r) {
    for (int c = 0; c < 4; ++c) {
      (*storage)(row_index, 4 * r + c) = transform(r, c);
    }
  }
}

Eigen::Matrix4d
KinematicChain::FkMatrix(const Eigen::Ref<const Eigen::VectorXd> &q) {
  ComputeIfNeeded(q);
  return TransformFromStorage(chain_transforms_, num_joints_);
}

Eigen::MatrixXd
KinematicChain::Jacobian(const Eigen::Ref<const Eigen::VectorXd> &q) {
  ComputeIfNeeded(q);
  const Eigen::Matrix4d ee_transform =
      TransformFromStorage(chain_transforms_, num_joints_);
  const Eigen::Vector3d p_ee = ee_transform.block<3, 1>(0, 3);
  jacobian_.setZero();

  for (int col = 0; col < num_dof_; ++col) {
    const int joint_index = actuated_indices_[col];
    const Eigen::Matrix4d joint_frame =
        TransformFromStorage(joint_transforms_, joint_index);
    const Eigen::Vector3d axis = joint_axes_.row(joint_index).transpose();
    const Eigen::Vector3d z_i = joint_frame.block<3, 3>(0, 0) * axis;
    const Eigen::Vector3d p_i = joint_frame.block<3, 1>(0, 3);
    joint_axis_cache_.row(col) = z_i.transpose();
    joint_origin_cache_.row(col) = p_i.transpose();

    const auto joint_type = static_cast<JointType>(joint_types_[joint_index]);
    if (joint_type == JointType::kRevolute) {
      jacobian_.block<3, 1>(0, col) = z_i.cross(p_ee - p_i);
      jacobian_.block<3, 1>(3, col) = z_i;
    } else if (joint_type == JointType::kPrismatic) {
      jacobian_.block<3, 1>(0, col) = z_i;
    }
  }
  joint_cache_valid_ = true;
  return jacobian_;
}

Eigen::MatrixXd
KinematicChain::LinkTransforms(const Eigen::Ref<const Eigen::VectorXd> &q) {
  ComputeIfNeeded(q);
  return chain_transforms_;
}

Eigen::MatrixXd KinematicChain::PositionJacobianAtPoint(
    const Eigen::Ref<const Eigen::VectorXd> &q, const int link_index,
    const Eigen::Ref<const Eigen::Vector3d> &point_world) {
  ComputeIfNeeded(q);
  if (link_index < 0 || link_index > num_joints_) {
    ThrowInvalidDimensions("link index out of range");
  }

  Eigen::MatrixXd position_jacobian = Eigen::MatrixXd::Zero(3, num_dof_);
  for (int col = 0; col < num_dof_; ++col) {
    const int joint_index = actuated_indices_[col];
    if (joint_index >= link_index) {
      continue;
    }

    Eigen::Vector3d z_i;
    Eigen::Vector3d p_i;
    if (joint_cache_valid_) {
      z_i = joint_axis_cache_.row(col).transpose();
      p_i = joint_origin_cache_.row(col).transpose();
    } else {
      const Eigen::Matrix4d joint_frame =
          TransformFromStorage(joint_transforms_, joint_index);
      const Eigen::Vector3d axis = joint_axes_.row(joint_index).transpose();
      z_i = joint_frame.block<3, 3>(0, 0) * axis;
      p_i = joint_frame.block<3, 1>(0, 3);
    }

    const auto joint_type = static_cast<JointType>(joint_types_[joint_index]);
    if (joint_type == JointType::kRevolute) {
      position_jacobian.block<3, 1>(0, col) = z_i.cross(point_world - p_i);
    } else if (joint_type == JointType::kPrismatic) {
      position_jacobian.block<3, 1>(0, col) = z_i;
    }
  }
  return position_jacobian;
}

} // namespace policy_execution_guardrails::intel_peg