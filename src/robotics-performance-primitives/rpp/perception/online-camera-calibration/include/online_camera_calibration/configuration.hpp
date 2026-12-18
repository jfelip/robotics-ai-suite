// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace online_camera_calibration
{

/// Configuration schema version this package reads.
constexpr int kConfigurationSchemaVersion = 2;

struct RigidTransform
{
  Eigen::Vector3d translation{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond rotation{Eigen::Quaterniond::Identity()};
};

struct CameraConfig
{
  std::string name;
  /// Optional; reported as the diagnostics hardware_id.
  std::string serial_number;
  bool enabled{true};
  std::string color_topic;
  std::string color_info_topic;
  std::string optical_frame;
  /// Child frame of the accepted base_frame_id -> camera transform.
  std::string link_frame;
  /// Accepted sensor_msgs/Image encodings, each one of supported_image_encodings().
  std::vector<std::string> expected_encodings;
};

struct TagConfig
{
  std::int64_t id{0};
  double size_m{0.0};
  /// Known tag pose in base_frame_id.
  RigidTransform pose_in_base;
};

/// How often frames are processed in each calibration mode.
struct ProcessingPolicy
{
  double calibration_rate_hz{20.0};
  double monitoring_rate_hz{1.0};
};

/// Checks of an accepted calibration that trigger a new calibration.
struct MonitoringPolicy
{
  double drift_translation_m{0.003};
  double drift_rotation_rad{0.0087};
  std::size_t drift_check_count{3};
};

struct FusionPolicy
{
  std::size_t window_capacity{90};
  std::int64_t window_duration_ns{6'000'000'000};
  std::size_t minimum_inliers{30};
  double outlier_percentile{0.90};
};

struct QualityPolicy
{
  double minimum_pixel_area{100.0};
  double maximum_reprojection_rms_px{2.0};
  double minimum_decision_margin{20.0};
};

struct AprilTagPolicy
{
  std::string family{"tag36h11"};
  double decimate{1.0};
  double blur{0.0};
  int threads{2};
  bool refine_edges{true};
  int pose_iterations{50};
  double minimum_span_px{16.0};
  int max_hamming{0};
  bool undistort{true};
};

struct InputPolicy
{
  double dead_stream_timeout_s{3.0};
  /// Frame transport of every camera: "image" (sensor_msgs/Image), "compressed" (the compressed
  /// transport of the color topic, decoded) or "shm" (rpp_camera_shm).
  std::string image_transport{"image"};
};

/// Gates a fused tag window must pass before its pose is accepted.
struct StabilityPolicy
{
  std::size_t minimum_valid_samples{30};
  double maximum_translation_spread_m{0.002};
  double maximum_rotation_spread_rad{0.0035};
};

struct PersistenceConfig
{
  bool enabled{false};
  std::string output_directory;
  double translation_change_threshold_m{0.001};
  double rotation_change_threshold_rad{0.005};
  std::size_t history_limit{20};
};

struct TfPolicy
{
  bool observation_enabled{true};
  std::string observation_topic{"/tf"};
  /// Child frame of tag observations; {family}, {id} and {camera} are substituted.
  std::string observation_child_template{"tag_{family}_{id}_obs_{camera}"};
  /// 0 publishes every processed observation.
  double observation_rate_hz{0.0};
  bool accepted_enabled{true};
  std::string accepted_topic{"/tf_static"};
};

struct OverlayConfig
{
  bool enabled{true};
  double rate_hz{20.0};
  double scale_factor{2.0};
  std::string topic_prefix{"/online_camera_calibration/debug"};
};

/// Validated calibration configuration (schema version 2).
struct CalibrationConfig
{
  std::string base_frame_id;
  ProcessingPolicy processing_policy;
  MonitoringPolicy monitoring_policy;
  FusionPolicy fusion_policy;
  QualityPolicy quality_policy;
  AprilTagPolicy apriltag_policy;
  InputPolicy input_policy;
  StabilityPolicy stability_policy;
  PersistenceConfig persistence;
  TfPolicy tf_policy;
  OverlayConfig overlay;
  std::vector<CameraConfig> cameras;
  std::vector<TagConfig> tags;
};

/// Reads and validates a YAML file. Throws std::runtime_error naming the
/// offending key for a missing, unknown or invalid entry.
CalibrationConfig load_configuration(const std::string & path);

/// Parses and validates YAML text; same errors as load_configuration().
CalibrationConfig parse_configuration(const std::string & yaml_text);

/// Checks the cross-field rules; throws std::runtime_error on the first violation.
void validate_configuration(const CalibrationConfig & config);

/// Image encodings the node converts: rgb8, bgr8, bgra8 and mono8.
const std::vector<std::string> & supported_image_encodings();

/// Expands {family}, {id} and {camera} in an observation frame template.
std::string expand_observation_frame(
  const std::string & frame_template, const std::string & family, std::int64_t id,
  const std::string & camera);

}  // namespace online_camera_calibration
