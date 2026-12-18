// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "online_camera_calibration/calibration_state.hpp"

#include <algorithm>

#include "online_camera_calibration/transform_math.hpp"

namespace online_camera_calibration
{

bool is_stable(const FusedPose & fused, const StabilityPolicy & policy)
{
  return fused.sample_count >= policy.minimum_valid_samples &&
         fused.translation_spread_m <= policy.maximum_translation_spread_m &&
         fused.rotation_spread_rad <= policy.maximum_rotation_spread_rad;
}

CalibrationState::CalibrationState(MonitoringPolicy policy) : policy_(policy) {}

AcceptanceOutcome CalibrationState::accept(const std::vector<AcceptanceCandidate> & candidates)
{
  if (candidates.empty()) {
    return AcceptanceOutcome::none;
  }
  const auto best = std::min_element(
    candidates.begin(), candidates.end(), [](const auto & left, const auto & right) {
      return left.fused.reprojection_rms_px < right.fused.reprojection_rms_px;
    });
  mode_ = CalibrationMode::monitoring;
  drifted_checks_ = 0;
  if (accepted_) {
    const auto difference = pose_difference(best->T_base_link, accepted_->T_base_link);
    if (within(difference, policy_.drift_translation_m, policy_.drift_rotation_rad)) {
      return AcceptanceOutcome::confirmed;
    }
  }
  accepted_ = AcceptedCalibration{best->tag_id, best->T_base_link};
  return AcceptanceOutcome::accepted;
}

MonitoringOutcome CalibrationState::monitor(const std::optional<Eigen::Isometry3d> & T_base_link)
{
  if (!T_base_link || !accepted_) {
    return MonitoringOutcome::no_evidence;
  }
  const auto difference = pose_difference(*T_base_link, accepted_->T_base_link);
  if (within(difference, policy_.drift_translation_m, policy_.drift_rotation_rad)) {
    drifted_checks_ = 0;
    return MonitoringOutcome::consistent;
  }
  if (++drifted_checks_ < policy_.drift_check_count) {
    return MonitoringOutcome::drifted;
  }
  restart();
  return MonitoringOutcome::recalibrate;
}

void CalibrationState::restore(const AcceptedCalibration & calibration)
{
  accepted_ = calibration;
  mode_ = CalibrationMode::monitoring;
  drifted_checks_ = 0;
}

void CalibrationState::restart()
{
  mode_ = CalibrationMode::calibrating;
  drifted_checks_ = 0;
}

}  // namespace online_camera_calibration
