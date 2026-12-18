// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "status_reporter.hpp"

#include <diagnostic_msgs/msg/key_value.hpp>
#include <string>

namespace online_camera_calibration
{
namespace
{

using diagnostic_msgs::msg::DiagnosticStatus;

void add(DiagnosticStatus & status, const std::string & key, const std::string & value)
{
  diagnostic_msgs::msg::KeyValue entry;
  entry.key = key;
  entry.value = value;
  status.values.push_back(std::move(entry));
}

void add(DiagnosticStatus & status, const std::string & key, double value)
{
  add(status, key, std::to_string(value));
}

DiagnosticStatus::_level_type level_for(CameraStatus status)
{
  if (status == CameraStatus::accepted) {
    return DiagnosticStatus::OK;
  }
  if (status == CameraStatus::input_rejected || status == CameraStatus::processing_error) {
    return DiagnosticStatus::ERROR;
  }
  return DiagnosticStatus::WARN;
}

void add_fused(DiagnosticStatus & status, const std::string & prefix, const FusedPose & fused)
{
  const auto & t = fused.pose.translation();
  const Eigen::Vector3d rpy = fused.pose.rotation().eulerAngles(0, 1, 2);
  add(status, prefix + "fused_tx_m", t.x());
  add(status, prefix + "fused_ty_m", t.y());
  add(status, prefix + "fused_tz_m", t.z());
  add(status, prefix + "fused_roll_rad", rpy.x());
  add(status, prefix + "fused_pitch_rad", rpy.y());
  add(status, prefix + "fused_yaw_rad", rpy.z());
  add(status, prefix + "fused_rms_px", fused.reprojection_rms_px);
  add(status, prefix + "fused_inliers", std::to_string(fused.inlier_count));
  add(status, prefix + "translation_mean_m", fused.translation_mean_deviation_m);
  add(status, prefix + "translation_p95_m", fused.translation_p95_deviation_m);
  add(status, prefix + "translation_p99_m", fused.translation_p99_deviation_m);
  add(status, prefix + "translation_spread_m", fused.translation_spread_m);
  add(status, prefix + "rotation_mean_rad", fused.rotation_mean_deviation_rad);
  add(status, prefix + "rotation_p95_rad", fused.rotation_p95_deviation_rad);
  add(status, prefix + "rotation_p99_rad", fused.rotation_p99_deviation_rad);
  add(status, prefix + "rotation_spread_rad", fused.rotation_spread_rad);
}

void add_metrics(DiagnosticStatus & status, const CameraPipeline & pipeline)
{
  const auto & metrics = pipeline.metrics();
  add(status, "detected_tags", std::to_string(pipeline.detected_tag_ids().size()));
  add(status, "input_fps", pipeline.input().input_fps());
  add(status, "detector_runtime_ms", metrics.detector_runtime_ms);
  add(status, "processing_runtime_ms", metrics.processing_runtime_ms);
  add(status, "overlay_runtime_ms", metrics.overlay_runtime_ms);
  add(status, "best_decision_margin", metrics.best_decision_margin);
  add(status, "best_pose_error_px", metrics.best_reprojection_rms_px);
}

void add_tags(DiagnosticStatus & status, const CameraPipeline & pipeline, std::size_t target)
{
  for (const auto & [tag_id, fused] : pipeline.fused()) {
    const auto prefix = "tag_" + std::to_string(tag_id) + "_";
    add(
      status, prefix + "samples",
      std::to_string(pipeline.sample_count(tag_id)) + "/" + std::to_string(target));
    if (fused) {
      add_fused(status, prefix, *fused);
    }
  }
}

}  // namespace

DiagnosticStatus camera_diagnostics(
  const CameraPipeline & pipeline, const CalibrationConfig & config, bool processing_enabled,
  std::size_t persistence_revision)
{
  DiagnosticStatus status;
  const auto & state = pipeline.state();
  status.name = "online_camera_calibration/" + pipeline.camera().name;
  status.hardware_id = pipeline.camera().serial_number;
  status.level = level_for(pipeline.status());
  status.message = to_string(pipeline.status());
  add(status, "processing_enabled", processing_enabled ? "true" : "false");
  add(status, "mode", state.mode() == CalibrationMode::calibrating ? "calibrating" : "monitoring");
  add(status, "drifted_checks", std::to_string(state.drifted_checks()));
  if (!pipeline.last_error().empty()) {
    add(status, "last_error", pipeline.last_error());
  }
  if (state.accepted()) {
    add(status, "accepted_tag_id", std::to_string(state.accepted()->tag_id));
  }
  add_metrics(status, pipeline);
  add_tags(status, pipeline, config.stability_policy.minimum_valid_samples);
  if (persistence_revision > 0) {
    add(status, "persistence_revision", std::to_string(persistence_revision));
  }
  return status;
}

}  // namespace online_camera_calibration
