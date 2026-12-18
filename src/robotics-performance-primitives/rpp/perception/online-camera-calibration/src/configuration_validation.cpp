// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>
#include <string>

#include "online_camera_calibration/apriltag_detector.hpp"
#include "online_camera_calibration/configuration.hpp"

namespace online_camera_calibration
{
namespace
{

void require(bool condition, const std::string & message)
{
  if (!condition) {
    throw std::runtime_error(message);
  }
}

bool positive(double value) { return std::isfinite(value) && value > 0.0; }

bool non_negative(double value) { return std::isfinite(value) && value >= 0.0; }

void validate_rates(const CalibrationConfig & config)
{
  const auto & processing = config.processing_policy;
  require(
    positive(processing.calibration_rate_hz),
    "processing_policy.calibration_rate_hz: must be positive and finite");
  require(
    positive(processing.monitoring_rate_hz),
    "processing_policy.monitoring_rate_hz: must be positive and finite");
  require(
    processing.monitoring_rate_hz <= processing.calibration_rate_hz,
    "processing_policy.monitoring_rate_hz: must not exceed calibration_rate_hz");
  const auto & monitoring = config.monitoring_policy;
  require(
    positive(monitoring.drift_translation_m),
    "monitoring_policy.drift_translation_m: must be positive and finite");
  require(
    positive(monitoring.drift_rotation_rad),
    "monitoring_policy.drift_rotation_rad: must be positive and finite");
  require(
    monitoring.drift_check_count >= 1, "monitoring_policy.drift_check_count: must be at least 1");
}

void validate_input(const CalibrationConfig & config)
{
  const auto & input = config.input_policy;
  require(
    positive(input.dead_stream_timeout_s),
    "input_policy.dead_stream_timeout_s: must be positive and finite");
  require(
    input.image_transport == "image" || input.image_transport == "shm" ||
      input.image_transport == "compressed",
    "input_policy.image_transport: unsupported transport " + input.image_transport +
      " (use image, shm or compressed)");
}

void validate_fusion_and_stability(const CalibrationConfig & config)
{
  const auto & fusion = config.fusion_policy;
  require(fusion.window_capacity >= 1, "fusion_policy.window_capacity: must be at least 1");
  require(fusion.window_duration_ns > 0, "fusion_policy.window_duration_s: must be positive");
  require(
    fusion.minimum_inliers >= 1 && fusion.minimum_inliers <= fusion.window_capacity,
    "fusion_policy.minimum_inliers: must be between 1 and window_capacity");
  require(
    fusion.outlier_percentile > 0.0 && fusion.outlier_percentile <= 1.0,
    "fusion_policy.outlier_percentile: must be in (0, 1]");
  const auto & stability = config.stability_policy;
  require(
    stability.minimum_valid_samples >= fusion.minimum_inliers,
    "stability_policy.minimum_valid_samples: must be at least fusion_policy.minimum_inliers");
  require(
    stability.minimum_valid_samples <= fusion.window_capacity,
    "stability_policy.minimum_valid_samples: must not exceed fusion_policy.window_capacity");
  // A window spans window_duration_s, so it holds at most this many processed frames.
  const double reachable_samples = static_cast<double>(fusion.window_duration_ns) * 1e-9 *
                                     config.processing_policy.calibration_rate_hz +
                                   1.0;
  require(
    static_cast<double>(stability.minimum_valid_samples) <= reachable_samples,
    "stability_policy.minimum_valid_samples: exceeds the samples a window of window_duration_s "
    "holds at processing_policy.calibration_rate_hz");
  require(
    positive(stability.maximum_translation_spread_m),
    "stability_policy.maximum_translation_spread_m: must be positive and finite");
  require(
    positive(stability.maximum_rotation_spread_rad),
    "stability_policy.maximum_rotation_spread_rad: must be positive and finite");
}

void validate_detection(const CalibrationConfig & config)
{
  const auto & quality = config.quality_policy;
  require(
    positive(quality.minimum_pixel_area),
    "quality_policy.minimum_pixel_area: must be positive and finite");
  require(
    positive(quality.maximum_reprojection_rms_px),
    "quality_policy.maximum_reprojection_rms_px: must be positive and finite");
  require(
    non_negative(quality.minimum_decision_margin),
    "quality_policy.minimum_decision_margin: must be non-negative and finite");
  const auto & apriltag = config.apriltag_policy;
  const auto & families = supported_tag_families();
  require(
    std::find(families.begin(), families.end(), apriltag.family) != families.end(),
    "apriltag_policy.family: unsupported family " + apriltag.family);
  require(positive(apriltag.decimate), "apriltag_policy.decimate: must be positive and finite");
  require(non_negative(apriltag.blur), "apriltag_policy.blur: must be non-negative and finite");
  require(apriltag.threads >= 1, "apriltag_policy.threads: must be at least 1");
  require(apriltag.pose_iterations >= 1, "apriltag_policy.pose_iterations: must be at least 1");
  require(
    non_negative(apriltag.minimum_span_px),
    "apriltag_policy.minimum_span_px: must be non-negative and finite");
  require(apriltag.max_hamming >= 0, "apriltag_policy.max_hamming: must be non-negative");
}

void validate_outputs(const CalibrationConfig & config)
{
  const auto & persistence = config.persistence;
  if (persistence.enabled) {
    require(!persistence.output_directory.empty(), "persistence.output_directory: is required");
    require(
      positive(persistence.translation_change_threshold_m),
      "persistence.translation_change_threshold_m: must be positive and finite");
    require(
      positive(persistence.rotation_change_threshold_rad),
      "persistence.rotation_change_threshold_rad: must be positive and finite");
    require(persistence.history_limit >= 1, "persistence.history_limit: must be at least 1");
  }
  const auto & tf = config.tf_policy;
  require(!tf.observation_topic.empty(), "tf_policy.observation_topic: must not be empty");
  require(!tf.accepted_topic.empty(), "tf_policy.accepted_topic: must not be empty");
  require(
    non_negative(tf.observation_rate_hz),
    "tf_policy.observation_rate_hz: must be non-negative and finite");
  expand_observation_frame(tf.observation_child_template, "family", 0, "camera");
  const auto & overlay = config.overlay;
  require(positive(overlay.rate_hz), "overlay.rate_hz: must be positive and finite");
  require(
    std::isfinite(overlay.scale_factor) && overlay.scale_factor >= 1.0,
    "overlay.scale_factor: must be finite and at least 1.0");
  require(!overlay.topic_prefix.empty(), "overlay.topic_prefix: must not be empty");
}

void validate_cameras(const std::vector<CameraConfig> & cameras)
{
  require(
    std::any_of(cameras.begin(), cameras.end(), [](const auto & c) { return c.enabled; }),
    "cameras: at least one camera must be enabled");
  std::set<std::string> names;
  std::set<std::string> link_frames;
  std::set<std::string> optical_frames;
  std::set<std::string> serials;
  for (const auto & camera : cameras) {
    require(names.insert(camera.name).second, "cameras: duplicate name " + camera.name);
    require(
      link_frames.insert(camera.link_frame).second,
      "cameras: duplicate link_frame " + camera.link_frame);
    require(
      optical_frames.insert(camera.optical_frame).second,
      "cameras: duplicate optical_frame " + camera.optical_frame);
    require(
      camera.serial_number.empty() || serials.insert(camera.serial_number).second,
      "cameras: duplicate serial_number " + camera.serial_number);
  }
}

void validate_tags(const std::vector<TagConfig> & tags)
{
  require(!tags.empty(), "tags: at least one tag is required");
  std::set<std::int64_t> ids;
  for (const auto & tag : tags) {
    const auto label = "tags: id " + std::to_string(tag.id);
    require(tag.id >= 0, label + " must be non-negative");
    require(ids.insert(tag.id).second, label + " is duplicated");
    require(positive(tag.size_m), label + " size_m must be positive and finite");
  }
}

}  // namespace

void validate_configuration(const CalibrationConfig & config)
{
  require(!config.base_frame_id.empty(), "base_frame_id: must not be empty");
  validate_rates(config);
  validate_input(config);
  validate_fusion_and_stability(config);
  validate_detection(config);
  validate_outputs(config);
  validate_cameras(config.cameras);
  validate_tags(config.tags);
}

}  // namespace online_camera_calibration
