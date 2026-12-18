// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "online_calibration_node.hpp"

#include <tf2/exceptions.h>

#include <algorithm>
#include <chrono>
#include <set>
#include <stdexcept>
#include <utility>

#include "debug_image_overlay.hpp"
#include "online_camera_calibration/transform_math.hpp"
#include "ros_conversions.hpp"
#include "status_reporter.hpp"

namespace online_camera_calibration
{
namespace
{

constexpr int kWarningThrottleMs = 5000;

std::chrono::steady_clock::duration period(double rate_hz)
{
  return std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(1.0 / rate_hz));
}

bool elapsed(const std::optional<SteadyTime> & last, SteadyTime now, double rate_hz)
{
  return !last || rate_hz <= 0.0 || now - *last >= period(rate_hz);
}

const char * mode_name(CalibrationMode mode)
{
  return mode == CalibrationMode::calibrating ? "calibrating" : "monitoring";
}

OverlayStatus overlay_status(
  const CameraContext & context, const CalibrationConfig & config,
  const std_msgs::msg::Header & header)
{
  const auto & pipeline = *context.pipeline;
  OverlayStatus status;
  status.camera_name = pipeline.camera().name;
  status.state = to_string(pipeline.status());
  status.mode = mode_name(pipeline.state().mode());
  if (pipeline.state().accepted()) {
    status.accepted_tag_id = pipeline.state().accepted()->tag_id;
  }
  status.stamp_sec = header.stamp.sec;
  status.stamp_nanosec = header.stamp.nanosec;
  status.input_fps = pipeline.input().input_fps();
  status.display_fps = context.display_fps;
  status.target_samples = config.stability_policy.minimum_valid_samples;
  for (const auto & [tag_id, fused] : pipeline.fused()) {
    status.configured_tag_ids.push_back(tag_id);
    const bool stable = fused && is_stable(*fused, config.stability_policy);
    status.fusion_rows.push_back({tag_id, pipeline.sample_count(tag_id), fused, stable});
  }
  return status;
}

visualization_msgs::msg::Marker tag_marker(
  const TagConfig & tag, std::size_t index, const std::string & frame, const std::string & family,
  const rclcpp::Time & stamp)
{
  const auto pose = to_isometry(tag.pose_in_base);
  const Eigen::Quaterniond rotation(pose.linear());
  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = frame;
  marker.header.stamp = stamp;
  marker.ns = "reference_tags";
  marker.id = static_cast<int>(index);
  marker.type = visualization_msgs::msg::Marker::CUBE;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose.position.x = pose.translation().x();
  marker.pose.position.y = pose.translation().y();
  marker.pose.position.z = pose.translation().z();
  marker.pose.orientation.x = rotation.x();
  marker.pose.orientation.y = rotation.y();
  marker.pose.orientation.z = rotation.z();
  marker.pose.orientation.w = rotation.w();
  marker.scale.x = tag.size_m;
  marker.scale.y = tag.size_m;
  marker.scale.z = 0.003;
  marker.color.r = index % 3 == 0 ? 1.0F : 0.1F;
  marker.color.g = index % 3 == 1 ? 1.0F : 0.6F;
  marker.color.b = index % 3 == 2 ? 1.0F : 0.1F;
  marker.color.a = 0.75F;
  marker.text = family + ":" + std::to_string(tag.id);
  return marker;
}

}  // namespace

OnlineCalibrationNode::OnlineCalibrationNode(const rclcpp::NodeOptions & options)
: Node("online_camera_calibration", options)
{
  const auto path = declare_parameter<std::string>("config", "");
  if (path.empty()) {
    throw std::runtime_error("parameter 'config' must name a calibration YAML file");
  }
  config_ = load_configuration(path);
  ensure_single_instance();
  if (config_.persistence.enabled) {
    store_.emplace(config_.persistence, config_.base_frame_id);
  }
  const auto reliable = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
  observation_publisher_ = create_publisher<tf2_msgs::msg::TFMessage>(
    config_.tf_policy.observation_topic, rclcpp::QoS(rclcpp::KeepLast(100)).reliable());
  accepted_publisher_ = create_publisher<tf2_msgs::msg::TFMessage>(
    config_.tf_policy.accepted_topic,
    rclcpp::QoS(rclcpp::KeepLast(100)).reliable().transient_local());
  marker_publisher_ = create_publisher<visualization_msgs::msg::MarkerArray>(
    "~/reference_tags", rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local());
  status_publisher_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("~/status", reliable);
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  create_cameras();
  publish_reference_markers();
  restore_persisted();
  enable_service_ = create_service<std_srvs::srv::SetBool>(
    "~/set_enabled", [this](
                       const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
                       std::shared_ptr<std_srvs::srv::SetBool::Response> response) {
      set_processing_enabled(request->data, *response);
    });
  timer_ = create_wall_timer(
    period(config_.processing_policy.calibration_rate_hz), [this] { on_timer(); });
  RCLCPP_INFO(
    get_logger(), "started with %zu cameras and %zu tags", cameras_.size(), config_.tags.size());
}

void OnlineCalibrationNode::ensure_single_instance()
{
  const auto names = get_node_names();
  if (std::count(names.begin(), names.end(), get_fully_qualified_name()) > 1) {
    throw std::runtime_error(
      std::string("another node named ") + get_fully_qualified_name() + " is already running");
  }
}

void OnlineCalibrationNode::create_cameras()
{
  const bool use_shm = config_.input_policy.image_transport == "shm";
  const bool use_compressed = config_.input_policy.image_transport == "compressed";
  for (const auto & camera : config_.cameras) {
    if (!camera.enabled) {
      continue;
    }
    auto context = std::make_unique<CameraContext>();
    context->pipeline = std::make_unique<CameraPipeline>(camera, config_);
    auto * pipeline = context->pipeline.get();
    auto * input = &pipeline->input();
    if (use_shm) {
      const auto base = shm_base_topic(camera.color_topic);
      context->shm_subscriber = std::make_unique<rpp_camera_shm::ShmFrameSubscriber>(
        this, base + "/shm/region", base + "/shm/frame",
        [this, pipeline](
          const rpp_camera_msgs::msg::SharedMemoryFrame & frame,
          const rpp_camera_shm::ShmFrameView & view) { on_shm_frame(*pipeline, frame, view); });
    } else if (use_compressed) {
      context->compressed_subscription = image_transport::create_subscription(
        this, camera.color_topic,
        [this, pipeline](sensor_msgs::msg::Image::ConstSharedPtr image) {
          on_image(*pipeline, std::move(image));
        },
        "compressed", rclcpp::SensorDataQoS().get_rmw_qos_profile());
    } else {
      context->image_subscription = create_subscription<sensor_msgs::msg::Image>(
        camera.color_topic, rclcpp::SensorDataQoS(),
        [this, pipeline](sensor_msgs::msg::Image::ConstSharedPtr image) {
          on_image(*pipeline, std::move(image));
        });
    }
    context->info_subscription = create_subscription<sensor_msgs::msg::CameraInfo>(
      camera.color_info_topic, rclcpp::SensorDataQoS(),
      [input](sensor_msgs::msg::CameraInfo::ConstSharedPtr info) {
        input->push_info(std::move(info));
      });
    if (config_.overlay.enabled) {
      context->overlay_publisher = create_publisher<sensor_msgs::msg::Image>(
        config_.overlay.topic_prefix + "/" + camera.name,
        rclcpp::QoS(rclcpp::KeepLast(2)).reliable());
    }
    cameras_.push_back(std::move(context));
  }
}

// Shared by both transports: every frame enters the camera input here.
void OnlineCalibrationNode::on_image(
  CameraPipeline & pipeline, sensor_msgs::msg::Image::ConstSharedPtr image)
{
  if (processing_enabled_) {
    pipeline.input().push_image(std::move(image), std::chrono::steady_clock::now());
  }
}

void OnlineCalibrationNode::on_shm_frame(
  CameraPipeline & pipeline, const rpp_camera_msgs::msg::SharedMemoryFrame & frame,
  const rpp_camera_shm::ShmFrameView & view)
{
  if (!processing_enabled_) {
    return;
  }
  try {
    on_image(pipeline, shm_frame_to_image(frame, view));
  } catch (const std::runtime_error & error) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), kWarningThrottleMs, "%s: %s", pipeline.camera().name.c_str(),
      error.what());
  }
}

void OnlineCalibrationNode::restore_persisted()
{
  if (!store_) {
    return;
  }
  std::set<std::int64_t> tag_ids;
  for (const auto & tag : config_.tags) {
    tag_ids.insert(tag.id);
  }
  for (auto & context : cameras_) {
    auto & pipeline = *context->pipeline;
    std::vector<std::string> warnings;
    const auto stored = store_->load_latest(pipeline.camera(), tag_ids, warnings);
    for (const auto & warning : warnings) {
      RCLCPP_WARN(get_logger(), "%s", warning.c_str());
    }
    if (!stored) {
      continue;
    }
    pipeline.state().restore({stored->tag_id, stored->T_base_link});
    pipeline.set_status(CameraStatus::accepted);
    publish_accepted(pipeline);
    RCLCPP_INFO(
      get_logger(), "restored the calibration of %s from revision %zu",
      pipeline.camera().name.c_str(), stored->revision);
  }
}

void OnlineCalibrationNode::publish_reference_markers()
{
  visualization_msgs::msg::MarkerArray markers;
  const auto stamp = now();
  for (std::size_t index = 0; index < config_.tags.size(); ++index) {
    markers.markers.push_back(tag_marker(
      config_.tags[index], index, config_.base_frame_id, config_.apriltag_policy.family, stamp));
  }
  marker_publisher_->publish(markers);
}

void OnlineCalibrationNode::on_timer()
{
  const auto now = std::chrono::steady_clock::now();
  if (!processing_enabled_) {
    for (auto & context : cameras_) {
      context->pipeline->set_status(CameraStatus::disabled);
    }
    publish_status(now, false);
    return;
  }
  for (auto & context : cameras_) {
    update_stream_state(*context, now);
    process_camera(*context, now);
  }
  publish_status(now, false);
}

void OnlineCalibrationNode::update_stream_state(CameraContext & context, SteadyTime now)
{
  auto & pipeline = *context.pipeline;
  const auto arrival = pipeline.input().last_arrival();
  if (!arrival) {
    pipeline.set_status(CameraStatus::waiting_for_input);
    return;
  }
  const double age_s = std::chrono::duration<double>(now - *arrival).count();
  if (age_s <= config_.input_policy.dead_stream_timeout_s) {
    return;
  }
  pipeline.set_status(CameraStatus::image_stream_stale);
  if (pipeline.last_frame() != nullptr && overlay_due(context, now)) {
    publish_overlay(context, *pipeline.last_frame(), {}, now);
  }
}

void OnlineCalibrationNode::process_camera(CameraContext & context, SteadyTime now)
{
  auto & pipeline = *context.pipeline;
  if (!pipeline.due(now)) {
    return;
  }
  const auto frame = pipeline.input().take();
  if (!frame) {
    return;
  }
  const auto processed = process_frame(pipeline, *frame);
  if (processed) {
    publish_observations(context, *processed, now);
    if (pipeline.state().mode() == CalibrationMode::calibrating) {
      pipeline.add_samples(*processed);
      calibrate(pipeline);
    } else {
      monitor(pipeline, *processed);
    }
    if (overlay_due(context, now)) {
      publish_overlay(context, *processed, processed->detection.tags, now);
    }
  }
  pipeline.mark_checked(now);
}

std::optional<ProcessedFrame> OnlineCalibrationNode::process_frame(
  CameraPipeline & pipeline, const CameraFrame & frame)
{
  try {
    auto processed = pipeline.process(frame, now().nanoseconds());
    if (!processed) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), kWarningThrottleMs, "%s: %s", pipeline.camera().name.c_str(),
        pipeline.last_error().c_str());
    }
    return processed;
  } catch (const std::exception & error) {
    pipeline.set_status(CameraStatus::processing_error);
    pipeline.set_error(error.what());
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), kWarningThrottleMs, "frame processing failed for %s: %s",
      pipeline.camera().name.c_str(), error.what());
    return std::nullopt;
  }
}

void OnlineCalibrationNode::calibrate(CameraPipeline & pipeline)
{
  if (!pipeline.has_stable_fusion()) {
    return;
  }
  const auto T_link_optical = link_from_optical(pipeline);
  if (!T_link_optical) {
    return;
  }
  const auto outcome = pipeline.state().accept(pipeline.candidates(*T_link_optical));
  if (outcome == AcceptanceOutcome::none) {
    return;
  }
  pipeline.set_status(CameraStatus::accepted);
  const auto & camera = pipeline.camera().name;
  if (outcome == AcceptanceOutcome::confirmed) {
    RCLCPP_INFO(get_logger(), "%s: recalibration confirmed the accepted pose", camera.c_str());
    return;
  }
  publish_accepted(pipeline);
  persist(pipeline);
  RCLCPP_INFO(
    get_logger(), "accepted the calibration of %s using tag %ld", camera.c_str(),
    static_cast<long>(pipeline.state().accepted()->tag_id));
}

void OnlineCalibrationNode::monitor(CameraPipeline & pipeline, const ProcessedFrame & frame)
{
  std::optional<Eigen::Isometry3d> estimate;
  if (!frame.usable.empty()) {
    const auto T_link_optical = link_from_optical(pipeline);
    if (!T_link_optical) {
      return;
    }
    estimate = pipeline.estimate(frame, *T_link_optical);
  }
  if (pipeline.state().monitor(estimate) != MonitoringOutcome::recalibrate) {
    return;
  }
  pipeline.restart_calibration();
  RCLCPP_WARN(
    get_logger(), "%s moved away from its accepted calibration in %zu checks; recalibrating",
    pipeline.camera().name.c_str(), config_.monitoring_policy.drift_check_count);
}

std::optional<Eigen::Isometry3d> OnlineCalibrationNode::link_from_optical(
  const CameraPipeline & pipeline)
{
  const auto & camera = pipeline.camera();
  try {
    return to_isometry(
      tf_buffer_->lookupTransform(camera.link_frame, camera.optical_frame, tf2::TimePointZero)
        .transform);
  } catch (const tf2::TransformException & error) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), kWarningThrottleMs, "waiting for TF %s <- %s: %s",
      camera.link_frame.c_str(), camera.optical_frame.c_str(), error.what());
    return std::nullopt;
  }
}

// Latched like a static broadcaster: every message carries the latest transform
// of each accepted camera, so late subscribers receive the full set.
void OnlineCalibrationNode::publish_accepted(const CameraPipeline & pipeline)
{
  if (!config_.tf_policy.accepted_enabled || !pipeline.state().accepted()) {
    return;
  }
  const auto & camera = pipeline.camera();
  accepted_transforms_[camera.link_frame] = to_transform_stamped(
    pipeline.state().accepted()->T_base_link, config_.base_frame_id, camera.link_frame, now());
  tf2_msgs::msg::TFMessage message;
  for (const auto & [frame, transform] : accepted_transforms_) {
    message.transforms.push_back(transform);
  }
  accepted_publisher_->publish(message);
}

void OnlineCalibrationNode::persist(CameraPipeline & pipeline)
{
  if (!store_) {
    return;
  }
  const auto & accepted = *pipeline.state().accepted();
  try {
    store_->save(pipeline.camera(), accepted.tag_id, accepted.T_base_link);
  } catch (const std::exception & error) {
    pipeline.set_error(std::string("persistence: ") + error.what());
    RCLCPP_ERROR(
      get_logger(), "cannot store the calibration of %s: %s", pipeline.camera().name.c_str(),
      error.what());
  }
}

void OnlineCalibrationNode::publish_observations(
  CameraContext & context, const ProcessedFrame & frame, SteadyTime now)
{
  const auto & tf = config_.tf_policy;
  if (
    !tf.observation_enabled || frame.usable.empty() ||
    !elapsed(context.last_observation, now, tf.observation_rate_hz)) {
    return;
  }
  const auto & camera = context.pipeline->camera();
  tf2_msgs::msg::TFMessage message;
  for (const auto & tag : frame.usable) {
    message.transforms.push_back(to_transform_stamped(
      tag.T_camera_tag, camera.optical_frame,
      expand_observation_frame(
        tf.observation_child_template, config_.apriltag_policy.family, tag.id, camera.name),
      frame.header.stamp));
  }
  observation_publisher_->publish(message);
  context.last_observation = now;
}

bool OnlineCalibrationNode::overlay_due(const CameraContext & context, SteadyTime now) const
{
  return context.overlay_publisher && context.overlay_publisher->get_subscription_count() > 0 &&
         elapsed(context.last_overlay, now, config_.overlay.rate_hz);
}

void OnlineCalibrationNode::publish_overlay(
  CameraContext & context, const ProcessedFrame & frame,
  const std::vector<TagDetection> & detections, SteadyTime now)
{
  const auto start = std::chrono::steady_clock::now();
  const auto image = render_debug_overlay(
    frame.detection.processed_image, detections, frame.intrinsics,
    overlay_status(context, config_, frame.header), config_.overlay.scale_factor);
  context.overlay_publisher->publish(to_image_message(image, frame.header));
  if (context.last_overlay) {
    const double interval_s = std::chrono::duration<double>(now - *context.last_overlay).count();
    context.display_fps = interval_s > 0.0 ? 1.0 / interval_s : 0.0;
  }
  context.last_overlay = now;
  context.pipeline->metrics().overlay_runtime_ms =
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
}

std::string OnlineCalibrationNode::status_signature() const
{
  std::string signature;
  for (const auto & context : cameras_) {
    const auto & pipeline = *context->pipeline;
    signature += to_string(pipeline.status()) + mode_name(pipeline.state().mode()) + ";";
  }
  return signature;
}

void OnlineCalibrationNode::publish_status(SteadyTime now, bool force)
{
  const bool calibrating =
    processing_enabled_ && std::any_of(cameras_.begin(), cameras_.end(), [](const auto & context) {
      return context->pipeline->state().mode() == CalibrationMode::calibrating;
    });
  auto signature = status_signature();
  const bool due = !next_status_ || now >= *next_status_;
  if (!force && !calibrating && !due && signature == last_status_signature_) {
    return;
  }
  diagnostic_msgs::msg::DiagnosticArray message;
  message.header.stamp = this->now();
  for (const auto & context : cameras_) {
    const auto & camera = context->pipeline->camera().name;
    message.status.push_back(camera_diagnostics(
      *context->pipeline, config_, processing_enabled_, store_ ? store_->revision(camera) : 0));
  }
  status_publisher_->publish(message);
  last_status_signature_ = std::move(signature);
  next_status_ = now + period(config_.processing_policy.monitoring_rate_hz);
}

void OnlineCalibrationNode::set_processing_enabled(
  bool enabled, std_srvs::srv::SetBool::Response & response)
{
  const bool changed = processing_enabled_ != enabled;
  processing_enabled_ = enabled;
  for (auto & context : cameras_) {
    context->pipeline->input().clear();
    context->pipeline->set_status(
      enabled ? CameraStatus::waiting_for_input : CameraStatus::disabled);
  }
  response.success = true;
  const std::string state = enabled ? "enabled" : "disabled";
  response.message = std::string("online calibration image processing ") +
                     (changed ? "" : "already ") + state +
                     (enabled ? "" : "; accepted static transforms retained");
  publish_status(std::chrono::steady_clock::now(), true);
}

}  // namespace online_camera_calibration
