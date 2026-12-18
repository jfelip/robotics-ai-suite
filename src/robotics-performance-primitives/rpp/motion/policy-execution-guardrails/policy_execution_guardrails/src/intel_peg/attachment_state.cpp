// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "policy_execution_guardrails/intel_peg/attachment_state.hpp"

// JointType is declared here; the evaluator does not instantiate or call a
// KinematicChain and has no FCL/ROS runtime dependency.
#include "policy_execution_guardrails/intel_peg/kinematic_chain.hpp"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace policy_execution_guardrails::intel_peg {
namespace {

constexpr double kMimicAgreementTolerance = 1e-9;

[[noreturn]] void Fail(const CollisionGeometryDescription &geometry,
                       const std::string &joint, const std::string &reason) {
  throw std::invalid_argument("attachment source link '" +
                              geometry.source_link_name + "', joint '" +
                              joint + "': " + reason);
}

struct JointDependency {
  Eigen::RowVectorXd derivative;
  Eigen::Vector3d axis{Eigen::Vector3d::Zero()};
  // Keep ancestry even if a zero multiplier cancels the derivative: an
  // explicit controlled-derived follower must not change the canonical pose.
  bool controlled_derived{false};
};

// Per-evaluation caches only. Validate the graph independently of state so an
// explicit override or zero multiplier cannot hide missing models or cycles.
class JointResolver {
public:
  JointResolver(const ChainDescription &chain,
                const CollisionGeometryDescription &geometry,
                const AttachmentJointState &state, double now_sec,
                double timeout_sec)
      : chain_(chain), geometry_(geometry), state_(state), now_sec_(now_sec),
        timeout_sec_(timeout_sec),
        num_dof_(static_cast<Eigen::Index>(chain.joint_names.size())) {
    for (Eigen::Index index = 0; index < num_dof_; ++index) {
      const auto &name = chain.joint_names[index];
      if (name.empty() || !controlled_indices_.emplace(name, index).second) {
        Fail(geometry_, name, "empty or duplicate controlled joint name");
      }
    }
  }

  const AttachmentJointDescription &Model(const std::string &name) const {
    const auto found = chain_.attachment_joint_models.find(name);
    if (found == chain_.attachment_joint_models.end()) {
      Fail(geometry_, name, "unknown attachment path joint or mimic driver");
    }
    if (found->second.name != name) {
      Fail(geometry_, name, "attachment model name does not match its key");
    }
    return found->second;
  }

  const JointDependency &Dependency(const std::string &name) {
    const auto cached = dependencies_.find(name);
    if (cached != dependencies_.end()) {
      return cached->second;
    }
    if (!visiting_.insert(name).second) {
      Fail(geometry_, name, "mimic dependency cycle");
    }
    const auto &model = Model(name);
    if (!model.origin.allFinite()) {
      Fail(geometry_, name, "nonfinite joint origin");
    }
    JointDependency result;
    result.derivative = Eigen::RowVectorXd::Zero(num_dof_);
    const auto controlled = controlled_indices_.find(name);
    const Eigen::Index *controlled_index =
        controlled != controlled_indices_.end() ? &controlled->second : nullptr;
    if (model.joint_type == static_cast<int>(JointType::kFixed)) {
      if (!model.mimic_driver.empty() || controlled_index != nullptr) {
        Fail(geometry_, name, "fixed joint cannot be a mimic or controlled DOF");
      }
    } else {
      ResolveMovableDependency(name, model, controlled_index, &result);
    }
    visiting_.erase(name);
    return dependencies_.emplace(name, std::move(result)).first->second;
  }

  double Position(const std::string &name) {
    const auto cached = positions_.find(name);
    if (cached != positions_.end()) {
      return cached->second;
    }
    const auto &model = Model(name);
    const auto &dependency = Dependency(name);
    double position = 0.0;
    if (model.joint_type != static_cast<int>(JointType::kFixed)) {
      const auto sample = state_.find(name);
      if (model.mimic_driver.empty()) {
        if (sample == state_.end()) {
          Fail(geometry_, name, "missing joint position");
        }
        ValidateSample(name, sample->second, true);
        position = sample->second.position;
      } else {
        bool explicit_override = false;
        if (sample != state_.end()) {
          const bool fresh = ValidateSample(
              name, sample->second, dependency.controlled_derived);
          explicit_override = fresh && !dependency.controlled_derived;
        }
        if (explicit_override) {
          position = sample->second.position;
        } else {
          // Do not request a driver value for a constant mimic. Dependency()
          // has already validated the complete graph, including that driver.
          position = model.mimic_offset;
          if (model.mimic_multiplier != 0.0) {
            position += model.mimic_multiplier * Position(model.mimic_driver);
          }
          if (!std::isfinite(position)) {
            Fail(geometry_, name, "nonfinite derived mimic position");
          }
          if (sample != state_.end() && dependency.controlled_derived) {
            const double scale = std::max(
                {1.0, std::abs(position), std::abs(sample->second.position)});
            if (std::abs(sample->second.position - position) >
                kMimicAgreementTolerance * scale) {
              Fail(geometry_, name,
                   "explicit follower disagrees with canonical mimic driver '" +
                       model.mimic_driver + "'");
            }
          }
        }
      }
    }
    positions_.emplace(name, position);
    return position;
  }

private:
  void ResolveMovableDependency(const std::string &name,
                                const AttachmentJointDescription &model,
                                const Eigen::Index *controlled_index,
                                JointDependency *result) {
    if (model.joint_type != static_cast<int>(JointType::kRevolute) &&
        model.joint_type != static_cast<int>(JointType::kPrismatic)) {
      Fail(geometry_, name, "unsupported joint type");
    }
    if (!model.axis.allFinite() || model.axis.cwiseAbs().maxCoeff() == 0.0) {
      Fail(geometry_, name, "zero or nonfinite joint axis");
    }
    result->axis = model.axis / model.axis.cwiseAbs().maxCoeff();
    result->axis.normalize();
    if (!model.mimic_driver.empty()) {
      ResolveMimicDependency(name, model, controlled_index != nullptr, result);
    } else if (controlled_index != nullptr) {
      result->controlled_derived = true;
      result->derivative[*controlled_index] = 1.0;
    }
  }

  void ResolveMimicDependency(const std::string &name,
                              const AttachmentJointDescription &model,
                              const bool controlled, JointDependency *result) {
    if (controlled) {
      Fail(geometry_, name, "mimic listed as an independent controlled DOF");
    }
    if (!std::isfinite(model.mimic_multiplier) ||
        !std::isfinite(model.mimic_offset)) {
      Fail(geometry_, name, "nonfinite mimic multiplier or offset");
    }
    const auto &driver = Dependency(model.mimic_driver);
    result->controlled_derived = driver.controlled_derived;
    result->derivative = model.mimic_multiplier * driver.derivative;
    if (!result->derivative.allFinite()) {
      Fail(geometry_, name, "nonfinite mimic derivative");
    }
  }

  bool ValidateSample(const std::string &name, const TimedJointPosition &sample,
                      bool require_fresh) const {
    if (!std::isfinite(sample.position)) {
      Fail(geometry_, name, "nonfinite joint position");
    }
    if (!std::isfinite(sample.received_time_sec)) {
      Fail(geometry_, name, "nonfinite received timestamp");
    }
    if (sample.received_time_sec > now_sec_) {
      Fail(geometry_, name, "future received timestamp");
    }
    if (now_sec_ - sample.received_time_sec > timeout_sec_) {
      if (require_fresh) {
        Fail(geometry_, name, "stale joint position (receive timestamp expired)");
      }
      return false;
    }
    if (require_fresh) {
      earliest_required_sample_sec_ = std::min(
          earliest_required_sample_sec_, sample.received_time_sec);
    }
    return true;
  }

  const ChainDescription &chain_;
  const CollisionGeometryDescription &geometry_;
  const AttachmentJointState &state_;
  const double now_sec_;
  const double timeout_sec_;
  const Eigen::Index num_dof_;
  std::unordered_map<std::string, Eigen::Index> controlled_indices_;
  std::unordered_map<std::string, JointDependency> dependencies_;
  std::unordered_map<std::string, double> positions_;
  std::unordered_set<std::string> visiting_;
  mutable double earliest_required_sample_sec_{
      std::numeric_limits<double>::infinity()};

public:
  double earliest_required_sample_sec() const {
    return earliest_required_sample_sec_;
  }
};

struct MotionContribution {
  int joint_type;
  Eigen::Vector3d axis;
  Eigen::Vector3d origin;
  Eigen::RowVectorXd derivative;
};

// Validates every path joint's dependency graph; true if any joint moves.
bool ResolveAttachmentPath(const CollisionGeometryDescription &geometry,
                           JointResolver *resolver) {
  std::unordered_set<std::string> path_joints;
  bool moving = false;
  for (const auto &name : geometry.attachment_path) {
    if (!path_joints.insert(name).second) {
      Fail(geometry, name, "repeated joint in attachment path");
    }
    resolver->Dependency(name);
    moving = moving ||
        resolver->Model(name).joint_type != static_cast<int>(JointType::kFixed);
  }
  return moving;
}

Eigen::Matrix4d JointMotion(const int joint_type, const Eigen::Vector3d &axis,
                            const double position) {
  Eigen::Matrix4d motion = Eigen::Matrix4d::Identity();
  if (joint_type == static_cast<int>(JointType::kRevolute)) {
    motion.block<3, 3>(0, 0) =
        Eigen::AngleAxisd(position, axis).toRotationMatrix();
  } else {
    motion.block<3, 1>(0, 3) = position * axis;
  }
  return motion;
}

void AccumulateJacobians(const std::vector<MotionContribution> &contributions,
                         AttachmentPose *result) {
  const Eigen::Vector3d final_origin = result->local_transform.block<3, 1>(0, 3);
  for (const auto &joint : contributions) {
    if (joint.joint_type == static_cast<int>(JointType::kRevolute)) {
      result->origin_jacobian.noalias() +=
          joint.axis.cross(final_origin - joint.origin) * joint.derivative;
      result->angular_jacobian.noalias() += joint.axis * joint.derivative;
    } else {
      result->origin_jacobian.noalias() += joint.axis * joint.derivative;
    }
  }
}

// Composes every joint origin * motion, then the raw collision origin, and
// accumulates the anchor-frame Jacobians of the resulting pose.
void ComposeMovingPose(const CollisionGeometryDescription &geometry,
                       JointResolver *resolver, AttachmentPose *result) {
  std::vector<MotionContribution> contributions;
  contributions.reserve(geometry.attachment_path.size());
  for (const auto &name : geometry.attachment_path) {
    const auto &model = resolver->Model(name);
    result->local_transform = (result->local_transform * model.origin).eval();
    if (model.joint_type == static_cast<int>(JointType::kFixed)) {
      continue;
    }
    const auto &dependency = resolver->Dependency(name);
    contributions.push_back({
        model.joint_type,
        result->local_transform.block<3, 3>(0, 0) * dependency.axis,
        result->local_transform.block<3, 1>(0, 3), dependency.derivative});
    const double position = resolver->Position(name);
    result->local_transform =
        (result->local_transform *
         JointMotion(model.joint_type, dependency.axis, position))
            .eval();
  }
  result->local_transform =
      (result->local_transform * geometry.collision_origin).eval();
  AccumulateJacobians(contributions, result);
}

} // namespace

AttachmentPose EvaluateAttachmentPose(
    const ChainDescription &chain,
    const CollisionGeometryDescription &geometry,
    const AttachmentJointState &state, double now_sec, double timeout_sec) {
  const std::string context_joint = geometry.attachment_path.empty()
      ? "<none>" : geometry.attachment_path.front();
  if (!std::isfinite(now_sec) || now_sec <= 0.0) {
    Fail(geometry, context_joint, "now_sec must be finite and positive");
  }
  if (!std::isfinite(timeout_sec) || timeout_sec <= 0.0) {
    Fail(geometry, context_joint, "timeout_sec must be finite and positive");
  }

  AttachmentPose result;
  const auto num_dof = static_cast<Eigen::Index>(chain.joint_names.size());
  result.origin_jacobian = Eigen::MatrixXd::Zero(3, num_dof);
  result.angular_jacobian = Eigen::MatrixXd::Zero(3, num_dof);
  JointResolver resolver(chain, geometry, state, now_sec, timeout_sec);
  if (!ResolveAttachmentPath(geometry, &resolver)) {
    if (!geometry.local_transform.allFinite()) {
      Fail(geometry, context_joint, "nonfinite local transform");
    }
    result.local_transform = geometry.local_transform;
    result.valid_until_sec = std::numeric_limits<double>::infinity();
    return result;
  }
  if (!geometry.collision_origin.allFinite()) {
    Fail(geometry, context_joint, "nonfinite collision origin");
  }
  ComposeMovingPose(geometry, &resolver, &result);
  if (!result.local_transform.allFinite() ||
      !result.origin_jacobian.allFinite() ||
      !result.angular_jacobian.allFinite()) {
    Fail(geometry, context_joint, "nonfinite attachment pose or Jacobian");
  }
  const double earliest = resolver.earliest_required_sample_sec();
  result.valid_until_sec = std::isfinite(earliest)
      ? earliest + timeout_sec
      : std::numeric_limits<double>::infinity();
  return result;
}

AttachmentPoseCache::AttachmentPoseCache(std::vector<int> geometry_indices)
    : geometry_indices_(std::move(geometry_indices)) {}

bool AttachmentPoseCache::Update(const ChainDescription &chain,
                                 const AttachmentStateSnapshot &snapshot,
                                 const double timeout_sec) {
  const bool valid_time = std::isfinite(snapshot.now_sec) &&
                         snapshot.now_sec > 0.0 &&
                         std::isfinite(timeout_sec) && timeout_sec > 0.0;
  if (valid_time && valid_ && generation_ == snapshot.generation &&
      timeout_sec_ == timeout_sec && snapshot.now_sec >= evaluated_at_sec_ &&
      snapshot.now_sec <= valid_until_sec_) {
    return false;
  }

  // Tag the result with exactly the evaluated snapshot, including failures.
  generation_ = snapshot.generation;
  evaluated_at_sec_ = snapshot.now_sec;
  timeout_sec_ = timeout_sec;
  valid_ = false;
  valid_until_sec_ = 0.0;
  failed_geometry_index_ = -1;
  poses_.clear();
  if (!valid_time) {
    message_ = "attachment snapshot time and timeout must be finite and positive";
    return true;
  }

  std::vector<AttachmentPose> evaluated_poses;
  evaluated_poses.reserve(geometry_indices_.size());
  double valid_until_sec = std::numeric_limits<double>::infinity();
  for (const int index : geometry_indices_) {
    try {
      const auto &geometry = chain.collision_geometries.at(index);
      evaluated_poses.push_back(EvaluateAttachmentPose(
          chain, geometry, snapshot.positions, snapshot.now_sec, timeout_sec));
      valid_until_sec = std::min(valid_until_sec,
                                evaluated_poses.back().valid_until_sec);
    } catch (const std::exception &error) {
      failed_geometry_index_ = index;
      message_ = error.what();
      return true;
    }
  }
  poses_ = std::move(evaluated_poses);
  valid_until_sec_ = valid_until_sec;
  message_ = "ready";
  valid_ = true;
  return true;
}

} // namespace policy_execution_guardrails::intel_peg