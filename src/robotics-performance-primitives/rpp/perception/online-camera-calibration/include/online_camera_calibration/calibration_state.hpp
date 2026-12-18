// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <Eigen/Geometry>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "online_camera_calibration/configuration.hpp"
#include "online_camera_calibration/pose_fusion.hpp"

namespace online_camera_calibration
{

enum class CalibrationMode
{
  /// Every frame feeds the fusion windows until a pose passes the stability gates.
  calibrating,
  /// An accepted pose is checked against single frames at the monitoring rate.
  monitoring,
};

struct AcceptedCalibration
{
  std::int64_t tag_id{0};
  Eigen::Isometry3d T_base_link{Eigen::Isometry3d::Identity()};
};

/// A tag whose fused window passed the stability gates, with the camera pose it implies.
struct AcceptanceCandidate
{
  std::int64_t tag_id{0};
  FusedPose fused;
  Eigen::Isometry3d T_base_link{Eigen::Isometry3d::Identity()};
};

enum class AcceptanceOutcome
{
  /// No candidate; keep calibrating.
  none,
  /// A new pose was accepted and must be published.
  accepted,
  /// The new estimate matches the accepted pose, which is kept.
  confirmed,
};

enum class MonitoringOutcome
{
  /// The frame had no usable tag.
  no_evidence,
  /// The frame agrees with the accepted pose.
  consistent,
  /// The frame disagrees; fewer than drift_check_count checks in a row so far.
  drifted,
  /// drift_check_count checks in a row disagreed; calibration restarts.
  recalibrate,
};

/// True when the fused window passes the stability gates.
bool is_stable(const FusedPose & fused, const StabilityPolicy & policy);

/// Calibration state of one camera: calibrate until accepted, then monitor.
///
/// An accepted pose stays accepted while a new calibration runs; it is only
/// replaced by an estimate that differs from it by at least the drift thresholds.
class CalibrationState
{
public:
  explicit CalibrationState(MonitoringPolicy policy);

  CalibrationMode mode() const { return mode_; }
  const std::optional<AcceptedCalibration> & accepted() const { return accepted_; }
  std::size_t drifted_checks() const { return drifted_checks_; }

  /// Calibrating mode: takes the candidate with the lowest fused reprojection RMS.
  AcceptanceOutcome accept(const std::vector<AcceptanceCandidate> & candidates);

  /// Monitoring mode: compares one frame's T_base_link estimate with the accepted pose.
  MonitoringOutcome monitor(const std::optional<Eigen::Isometry3d> & T_base_link);

  /// Adopts a persisted calibration and monitors it.
  void restore(const AcceptedCalibration & calibration);

  /// Starts a new calibration; the accepted pose, if any, is kept until replaced.
  void restart();

private:
  MonitoringPolicy policy_;
  CalibrationMode mode_{CalibrationMode::calibrating};
  std::optional<AcceptedCalibration> accepted_;
  std::size_t drifted_checks_{0};
};

}  // namespace online_camera_calibration
