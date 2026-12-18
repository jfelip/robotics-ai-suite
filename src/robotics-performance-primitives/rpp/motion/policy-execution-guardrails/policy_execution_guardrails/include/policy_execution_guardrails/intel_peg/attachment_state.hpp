// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "policy_execution_guardrails/intel_peg/urdf_collision_model.hpp"

#include <Eigen/Core>

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace policy_execution_guardrails::intel_peg {

struct TimedJointPosition {
  double position{0.0};
  double received_time_sec{0.0};
};

using AttachmentJointState =
    std::unordered_map<std::string, TimedJointPosition>;

// Capture all three fields together under the input-state mutex, then keep
// them immutable for the tick. Generations identify samples, not their age.
// Individual joints may have different receive times (partial messages).
struct AttachmentStateSnapshot {
  AttachmentJointState positions;
  std::uint64_t generation{0};
  double now_sec{0.0};
};

struct AttachmentPose {
  Eigen::Matrix4d local_transform{Eigen::Matrix4d::Identity()};
  Eigen::MatrixXd origin_jacobian;
  Eigen::MatrixXd angular_jacobian;
  // Earliest required sample time plus timeout. Infinite means the pose only
  // depends on fixed geometry and does not expire from input freshness.
  double valid_until_sec{0.0};
};

// Evaluate one immutable tick snapshot, without changing model or input state.
// now_sec and timeout_sec must be finite and strictly positive, in the same
// clock domain as received_time_sec. Age == timeout_sec is still fresh.
// Only required state is read; fixed paths require none. Missing, expired,
// nonfinite or future required state throws std::invalid_argument with source
// and joint identity. Invalid topology and nonfinite results also throw.
//
// A fresh explicit passive-derived mimic may override its driver (even when
// driver state is absent); an expired passive follower falls back to its
// driver. Nonfinite/future explicit follower samples are rejected. A mimic
// with any controlled ancestor always uses the canonical recursive value;
// any supplied follower must be fresh and agree within
// 1e-9 * max(1, abs(explicit), abs(canonical)). Zero multipliers need no driver
// state, but their entire dependency model must still be valid.
//
// local_transform maps collision coordinates into the nearest chain anchor.
// Both Jacobians are 3 x joint_names.size(), ordered by joint_names, expressed
// in anchor coordinates with the anchor held fixed. angular_jacobian is the
// spatial angular derivative (dR/dq_i = [angular_i]x R), NOT Euler rates.
// For a collision-local witness w, let r = local_transform.block<3,3>(0,0) * w:
//   J_extra(:, i) = origin_jacobian(:, i) + angular_jacobian(:, i) cross r.
// The total world-point derivative is the anchor's point Jacobian evaluated
// at the CURRENT world witness, plus R_world_anchor * J_extra. Do not rotate
// these Jacobians by the collision rotation or add the anchor twice.
//
// Empty/all-fixed paths return geometry.local_transform and zero derivatives
// (including the loader's static-obstacle layout). Moving paths compose every
// joint origin * motion, then raw collision_origin; legacy single-joint fields
// and the diagnostic default local_transform are not used for moving paths.
AttachmentPose EvaluateAttachmentPose(
    const ChainDescription &chain,
    const CollisionGeometryDescription &geometry,
    const AttachmentJointState &state, double now_sec, double timeout_sec);

// Control-thread-owned cache for a fixed model and ordered geometry selection.
// No callback/live generation is consulted. A newer arrival cannot invalidate
// the current tick; the next tick captures it and refreshes this cache.
class AttachmentPoseCache {
public:
  explicit AttachmentPoseCache(std::vector<int> geometry_indices = {});

  // Returns true if evaluated, false if the matching fresh cache was reused.
  // Invalid evaluations clear poses and retain a specific error, never ready.
  bool Update(const ChainDescription &chain,
              const AttachmentStateSnapshot &snapshot, double timeout_sec);

  bool valid() const { return valid_; }
  std::uint64_t generation() const { return generation_; }
  double valid_until_sec() const { return valid_until_sec_; }
  const std::vector<AttachmentPose> &poses() const { return poses_; }
  const std::string &message() const { return message_; }
  int failed_geometry_index() const { return failed_geometry_index_; }

private:
  std::vector<int> geometry_indices_;
  std::vector<AttachmentPose> poses_;
  bool valid_{false};
  std::uint64_t generation_{0};
  double evaluated_at_sec_{0.0};
  double timeout_sec_{0.0};
  double valid_until_sec_{0.0};
  std::string message_{"waiting for attachment state evaluation"};
  int failed_geometry_index_{-1};
};

} // namespace policy_execution_guardrails::intel_peg