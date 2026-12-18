// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "online_camera_calibration/configuration.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>

namespace online_camera_calibration
{
namespace
{

/// Reads the keys of one YAML map and rejects the keys it never read.
class MapReader
{
public:
  MapReader(const YAML::Node & node, std::string context)
  : node_(node), context_(std::move(context))
  {
    if (!node_.IsMap()) {
      throw std::runtime_error(context_ + ": must be a map");
    }
  }

  template <typename T>
  T optional(const std::string & key, T fallback)
  {
    const auto value = child(key);
    return value ? convert<T>(value, key) : fallback;
  }

  template <typename T>
  T required(const std::string & key)
  {
    const auto value = child(key);
    if (!value) {
      throw std::runtime_error(where(key) + ": is required");
    }
    return convert<T>(value, key);
  }

  std::string required_text(const std::string & key)
  {
    auto value = required<std::string>(key);
    if (value.empty()) {
      throw std::runtime_error(where(key) + ": must not be empty");
    }
    return value;
  }

  YAML::Node child(const std::string & key)
  {
    read_.insert(key);
    return node_[key];
  }

  std::string where(const std::string & key) const { return context_ + "." + key; }

  /// Throws for the first key that was never read.
  void finish() const
  {
    for (const auto & entry : node_) {
      const auto key = entry.first.as<std::string>();
      if (read_.count(key) == 0) {
        throw std::runtime_error(context_ + ": unknown key '" + key + "'");
      }
    }
  }

private:
  template <typename T>
  T convert(const YAML::Node & value, const std::string & key) const
  {
    try {
      return value.as<T>();
    } catch (const YAML::Exception &) {
      throw std::runtime_error(where(key) + ": has the wrong type");
    }
  }

  YAML::Node node_;
  std::string context_;
  std::set<std::string> read_;
};

/// Calls parse with a reader for the optional section `key`, then rejects unknown keys.
template <typename Parse>
void read_section(MapReader & root, const std::string & key, Parse parse)
{
  const auto node = root.child(key);
  if (!node) {
    return;
  }
  MapReader section(node, key);
  parse(section);
  section.finish();
}

void read_processing(MapReader & reader, ProcessingPolicy & policy)
{
  policy.calibration_rate_hz = reader.optional("calibration_rate_hz", policy.calibration_rate_hz);
  policy.monitoring_rate_hz = reader.optional("monitoring_rate_hz", policy.monitoring_rate_hz);
}

void read_monitoring(MapReader & reader, MonitoringPolicy & policy)
{
  policy.drift_translation_m = reader.optional("drift_translation_m", policy.drift_translation_m);
  policy.drift_rotation_rad = reader.optional("drift_rotation_rad", policy.drift_rotation_rad);
  policy.drift_check_count = reader.optional("drift_check_count", policy.drift_check_count);
}

void read_fusion(MapReader & reader, FusionPolicy & policy)
{
  policy.window_capacity = reader.optional("window_capacity", policy.window_capacity);
  const double duration_s =
    reader.optional("window_duration_s", static_cast<double>(policy.window_duration_ns) * 1e-9);
  if (!std::isfinite(duration_s) || duration_s <= 0.0) {
    throw std::runtime_error("fusion_policy.window_duration_s: must be positive and finite");
  }
  policy.window_duration_ns = static_cast<std::int64_t>(duration_s * 1e9);
  policy.minimum_inliers = reader.optional("minimum_inliers", policy.minimum_inliers);
  policy.outlier_percentile = reader.optional("outlier_percentile", policy.outlier_percentile);
}

void read_quality(MapReader & reader, QualityPolicy & policy)
{
  policy.minimum_pixel_area = reader.optional("minimum_pixel_area", policy.minimum_pixel_area);
  policy.maximum_reprojection_rms_px =
    reader.optional("maximum_reprojection_rms_px", policy.maximum_reprojection_rms_px);
  policy.minimum_decision_margin =
    reader.optional("minimum_decision_margin", policy.minimum_decision_margin);
}

void read_apriltag(MapReader & reader, AprilTagPolicy & policy)
{
  policy.family = reader.optional("family", policy.family);
  policy.decimate = reader.optional("decimate", policy.decimate);
  policy.blur = reader.optional("blur", policy.blur);
  policy.threads = reader.optional("threads", policy.threads);
  policy.refine_edges = reader.optional("refine_edges", policy.refine_edges);
  policy.pose_iterations = reader.optional("pose_iterations", policy.pose_iterations);
  policy.minimum_span_px = reader.optional("minimum_span_px", policy.minimum_span_px);
  policy.max_hamming = reader.optional("max_hamming", policy.max_hamming);
  policy.undistort = reader.optional("undistort", policy.undistort);
}

void read_input(MapReader & reader, InputPolicy & policy)
{
  policy.dead_stream_timeout_s =
    reader.optional("dead_stream_timeout_s", policy.dead_stream_timeout_s);
  policy.image_transport = reader.optional("image_transport", policy.image_transport);
}

void read_stability(MapReader & reader, StabilityPolicy & policy)
{
  policy.minimum_valid_samples =
    reader.optional("minimum_valid_samples", policy.minimum_valid_samples);
  policy.maximum_translation_spread_m =
    reader.optional("maximum_translation_spread_m", policy.maximum_translation_spread_m);
  policy.maximum_rotation_spread_rad =
    reader.optional("maximum_rotation_spread_rad", policy.maximum_rotation_spread_rad);
}

void read_persistence(MapReader & reader, PersistenceConfig & persistence)
{
  persistence.enabled = reader.optional("enabled", persistence.enabled);
  persistence.output_directory = reader.optional("output_directory", persistence.output_directory);
  persistence.translation_change_threshold_m =
    reader.optional("translation_change_threshold_m", persistence.translation_change_threshold_m);
  persistence.rotation_change_threshold_rad =
    reader.optional("rotation_change_threshold_rad", persistence.rotation_change_threshold_rad);
  persistence.history_limit = reader.optional("history_limit", persistence.history_limit);
}

void read_tf(MapReader & reader, TfPolicy & policy)
{
  policy.observation_enabled = reader.optional("observation_enabled", policy.observation_enabled);
  policy.observation_topic = reader.optional("observation_topic", policy.observation_topic);
  policy.observation_child_template =
    reader.optional("observation_child_template", policy.observation_child_template);
  policy.observation_rate_hz = reader.optional("observation_rate_hz", policy.observation_rate_hz);
  policy.accepted_enabled = reader.optional("accepted_enabled", policy.accepted_enabled);
  policy.accepted_topic = reader.optional("accepted_topic", policy.accepted_topic);
}

void read_overlay(MapReader & reader, OverlayConfig & overlay)
{
  overlay.enabled = reader.optional("enabled", overlay.enabled);
  overlay.rate_hz = reader.optional("rate_hz", overlay.rate_hz);
  overlay.scale_factor = reader.optional("scale_factor", overlay.scale_factor);
  overlay.topic_prefix = reader.optional("topic_prefix", overlay.topic_prefix);
}

std::vector<std::string> read_encodings(MapReader & reader)
{
  const auto node = reader.child("expected_encoding");
  if (!node) {
    return supported_image_encodings();
  }
  std::vector<std::string> encodings;
  try {
    encodings = node.IsSequence() ? node.as<std::vector<std::string>>()
                                  : std::vector<std::string>{node.as<std::string>()};
  } catch (const YAML::Exception &) {
    throw std::runtime_error(reader.where("expected_encoding") + ": has the wrong type");
  }
  if (encodings.empty()) {
    throw std::runtime_error(reader.where("expected_encoding") + ": must not be empty");
  }
  const auto & supported = supported_image_encodings();
  for (const auto & encoding : encodings) {
    if (std::find(supported.begin(), supported.end(), encoding) == supported.end()) {
      throw std::runtime_error(reader.where("expected_encoding") + ": unsupported " + encoding);
    }
  }
  return encodings;
}

CameraConfig read_camera(const YAML::Node & node, const std::string & context)
{
  MapReader reader(node, context);
  CameraConfig camera;
  camera.name = reader.required_text("name");
  camera.serial_number = reader.optional<std::string>("serial_number", "");
  camera.enabled = reader.optional("enabled", camera.enabled);
  camera.color_topic = reader.required_text("color_topic");
  camera.color_info_topic = reader.required_text("color_info_topic");
  camera.optical_frame = reader.required_text("optical_frame");
  camera.link_frame = reader.required_text("link_frame");
  camera.expected_encodings = read_encodings(reader);
  reader.finish();
  return camera;
}

RigidTransform read_pose(const YAML::Node & node, const std::string & context)
{
  MapReader reader(node, context);
  const auto translation = reader.required<std::vector<double>>("translation_m");
  const auto quaternion = reader.required<std::vector<double>>("quaternion_xyzw");
  reader.finish();
  if (translation.size() != 3 || quaternion.size() != 4) {
    throw std::runtime_error(context + ": needs 3 translation_m and 4 quaternion_xyzw values");
  }
  RigidTransform pose;
  pose.translation = Eigen::Vector3d(translation[0], translation[1], translation[2]);
  pose.rotation = Eigen::Quaterniond(quaternion[3], quaternion[0], quaternion[1], quaternion[2]);
  if (!pose.translation.allFinite() || !pose.rotation.coeffs().allFinite()) {
    throw std::runtime_error(context + ": contains non-finite values");
  }
  if (std::abs(pose.rotation.norm() - 1.0) > 1e-6) {
    throw std::runtime_error(context + ".quaternion_xyzw: must be normalized");
  }
  return pose;
}

TagConfig read_tag(const YAML::Node & node, const std::string & context)
{
  MapReader reader(node, context);
  TagConfig tag;
  tag.id = reader.required<std::int64_t>("id");
  tag.size_m = reader.required<double>("size_m");
  const auto pose = reader.child("pose_in_base");
  if (!pose) {
    throw std::runtime_error(reader.where("pose_in_base") + ": is required");
  }
  tag.pose_in_base = read_pose(pose, reader.where("pose_in_base"));
  reader.finish();
  return tag;
}

template <typename Item, typename Read>
std::vector<Item> read_list(MapReader & root, const std::string & key, Read read)
{
  const auto node = root.child(key);
  if (!node || !node.IsSequence()) {
    throw std::runtime_error(key + ": must be a list");
  }
  std::vector<Item> items;
  for (std::size_t index = 0; index < node.size(); ++index) {
    items.push_back(read(node[index], key + "[" + std::to_string(index) + "]"));
  }
  return items;
}

void check_schema_version(MapReader & root)
{
  const auto version = root.required<int>("schema_version");
  if (version != kConfigurationSchemaVersion) {
    throw std::runtime_error(
      "schema_version: " + std::to_string(version) + " is not supported; this package reads " +
      std::to_string(kConfigurationSchemaVersion) + " (see the README)");
  }
}

CalibrationConfig read_configuration(const YAML::Node & document)
{
  MapReader root(document, "configuration");
  check_schema_version(root);
  CalibrationConfig config;
  config.base_frame_id = root.required_text("base_frame_id");
  read_section(
    root, "processing_policy", [&](auto & r) { read_processing(r, config.processing_policy); });
  read_section(
    root, "monitoring_policy", [&](auto & r) { read_monitoring(r, config.monitoring_policy); });
  read_section(root, "fusion_policy", [&](auto & r) { read_fusion(r, config.fusion_policy); });
  read_section(root, "quality_policy", [&](auto & r) { read_quality(r, config.quality_policy); });
  read_section(
    root, "apriltag_policy", [&](auto & r) { read_apriltag(r, config.apriltag_policy); });
  read_section(root, "input_policy", [&](auto & r) { read_input(r, config.input_policy); });
  read_section(
    root, "stability_policy", [&](auto & r) { read_stability(r, config.stability_policy); });
  read_section(root, "persistence", [&](auto & r) { read_persistence(r, config.persistence); });
  read_section(root, "tf_policy", [&](auto & r) { read_tf(r, config.tf_policy); });
  read_section(root, "overlay", [&](auto & r) { read_overlay(r, config.overlay); });
  config.cameras = read_list<CameraConfig>(root, "cameras", read_camera);
  config.tags = read_list<TagConfig>(root, "tags", read_tag);
  root.finish();
  validate_configuration(config);
  return config;
}

}  // namespace

CalibrationConfig load_configuration(const std::string & path)
{
  YAML::Node document;
  try {
    document = YAML::LoadFile(path);
  } catch (const YAML::Exception & error) {
    throw std::runtime_error("cannot read configuration " + path + ": " + error.what());
  }
  return read_configuration(document);
}

CalibrationConfig parse_configuration(const std::string & yaml_text)
{
  YAML::Node document;
  try {
    document = YAML::Load(yaml_text);
  } catch (const YAML::Exception & error) {
    throw std::runtime_error(std::string("cannot parse configuration: ") + error.what());
  }
  return read_configuration(document);
}

const std::vector<std::string> & supported_image_encodings()
{
  static const std::vector<std::string> encodings{"bgr8", "rgb8", "bgra8", "mono8"};
  return encodings;
}

std::string expand_observation_frame(
  const std::string & frame_template, const std::string & family, std::int64_t id,
  const std::string & camera)
{
  std::string value = frame_template;
  const std::array<std::pair<std::string, std::string>, 3> substitutions{
    {{"{family}", family}, {"{id}", std::to_string(id)}, {"{camera}", camera}}};
  for (const auto & [token, replacement] : substitutions) {
    for (auto position = value.find(token); position != std::string::npos;
         position = value.find(token, position + replacement.size())) {
      value.replace(position, token.size(), replacement);
    }
  }
  if (value.empty() || value.find_first_of("{}") != std::string::npos) {
    throw std::runtime_error("observation frame template expands to an invalid frame: " + value);
  }
  return value;
}

}  // namespace online_camera_calibration
