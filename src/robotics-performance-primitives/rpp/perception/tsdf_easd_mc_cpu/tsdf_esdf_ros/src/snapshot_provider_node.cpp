// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <image_transport/image_transport.hpp>
#include <map>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <rpp_camera_shm/shm_frame_subscriber.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <stdexcept>
#include <string>
#include <tsdf_esdf_msgs/msg/snapshot_manifest.hpp>
#include <tsdf_esdf_ros/asynchronous_camera_matcher.hpp>
#include <tsdf_esdf_ros/bounded_camera_queue.hpp>
#include <tsdf_esdf_ros/live_camera_configuration.hpp>
#include <tsdf_esdf_ros/live_capture_cohort.hpp>
#include <tsdf_esdf_ros/ros_message_mapping.hpp>
#include <tsdf_esdf_ros/tf2_validation.hpp>
#include <vector>

namespace
{

constexpr double kMillisecondsToNanoseconds = 1e6;
constexpr int kWarningThrottleMs = 5000;
constexpr double kTfLookupTimeoutSec = 0.1;

double durationMilliseconds(
  const std::chrono::steady_clock::time_point & begin,
  const std::chrono::steady_clock::time_point & end)
{
  return std::chrono::duration<double, std::milli>(end - begin).count();
}

bool stampLess(const builtin_interfaces::msg::Time & a, const builtin_interfaces::msg::Time & b)
{
  return tsdf_esdf_ros::timeToNanoseconds(a) < tsdf_esdf_ros::timeToNanoseconds(b);
}

class SnapshotProviderNode final : public rclcpp::Node
{
public:
  SnapshotProviderNode()
  : Node("tsdf_esdf_snapshot_provider"),
    config_(loadConfiguration()),
    camera_ids_(config_.camera_ids),
    cohort_(camera_ids_, config_.max_skew_nanoseconds),
    matcher_(config_.max_skew_nanoseconds, config_.prefer_newest_cohort),
    sequence_(0u),
    last_emitted_stamp_ns_(0u),
    active_provider_epoch_(config_.provider_epoch),
    tf_buffer_(get_clock()),
    tf_listener_(tf_buffer_)
  {
    manifest_publisher_ = create_publisher<tsdf_esdf_msgs::msg::SnapshotManifest>(
      declare_parameter<std::string>("manifest_topic", "snapshot/manifest"),
      rclcpp::QoS(1).reliable().durability_volatile());

    reconnect_service_ = create_service<std_srvs::srv::Trigger>(
      "reconnect_cameras", [this](
                             const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                             std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        resetCaptureState();
        response->success = true;
        response->message = "snapshot provider queues and epoch reset";
        RCLCPP_WARN(
          get_logger(), "snapshot provider restarted epoch=%lu",
          static_cast<unsigned long>(active_provider_epoch_));
      });

    configureRuntimeParameters();
    createCameraSubscriptions();

    RCLCPP_INFO(
      get_logger(),
      "snapshot provider active: rig=%s cameras=%zu epoch=%lu "
      "image_transport=%s",
      config_.provider_instance.c_str(), camera_ids_.size(),
      static_cast<unsigned long>(active_provider_epoch_), image_transport_.c_str());
    diagnostics_timer_ = create_wall_timer(std::chrono::seconds(5), [this]() { logDiagnostics(); });
  }

private:
  using ImageQueue = tsdf_esdf_ros::BoundedCameraQueue<sensor_msgs::msg::Image::ConstSharedPtr>;

  static std::string cameraTopic(std::string pattern, const std::string & camera_id)
  {
    const std::string placeholder = "{camera_id}";
    std::size_t position = pattern.find(placeholder);
    if (position == std::string::npos) {
      throw std::invalid_argument("camera topic pattern must contain at least one {camera_id}");
    }
    while (position != std::string::npos) {
      pattern.replace(position, placeholder.size(), camera_id);
      position = pattern.find(placeholder, position + camera_id.size());
    }
    return pattern;
  }

  void configureRuntimeParameters()
  {
    run_duration_ms_ = declare_parameter<std::int64_t>("run_duration_ms", 0);
    if (run_duration_ms_ < 0) {
      throw std::invalid_argument("run_duration_ms must be non-negative; zero means continuous");
    }
    if (run_duration_ms_ > 0) {
      shutdown_timer_ = create_wall_timer(std::chrono::milliseconds(run_duration_ms_), [this]() {
        RCLCPP_INFO(get_logger(), "run duration reached; stopping snapshot provider");
        rclcpp::shutdown();
      });
    }

    image_transport_ = declare_parameter<std::string>("image_transport", "shm");
    if (
      image_transport_ != "shm" && image_transport_ != "image" &&
      image_transport_ != "compressed") {
      throw std::invalid_argument("image_transport must be shm, image or compressed");
    }
    depth_images_are_rectified_ = declare_parameter<bool>("depth_images_are_rectified", false);
    telemetry_period_ms_ = declare_parameter<std::int64_t>("telemetry_period_ms", 1000);
    if (telemetry_period_ms_ <= 0) {
      throw std::invalid_argument("telemetry_period_ms must be positive");
    }
    update_mode_ = declare_parameter<std::string>("update_mode", "cohort");
    minimum_observation_count_ =
      static_cast<std::size_t>(declare_parameter<std::int64_t>("minimum_observation_count", 1));
    if (update_mode_ != "cohort" && update_mode_ != "latest_available") {
      throw std::invalid_argument("update_mode must be cohort or latest_available");
    }
    if (minimum_observation_count_ == 0u || minimum_observation_count_ > camera_ids_.size()) {
      throw std::invalid_argument(
        "minimum_observation_count must be within the configured camera set");
    }
  }

  void createCameraSubscriptions()
  {
    const std::string depth_region_topic_pattern = declare_parameter<std::string>(
      "depth_shm_region_topic_pattern", "/{camera_id}/aligned_depth_to_color/shm/region");
    const std::string depth_frame_topic_pattern = declare_parameter<std::string>(
      "depth_shm_frame_topic_pattern", "/{camera_id}/aligned_depth_to_color/shm/frame");
    const std::string depth_image_topic_pattern = declare_parameter<std::string>(
      "depth_image_topic_pattern", "/{camera_id}/aligned_depth_to_color/image_raw");
    const std::string info_topic_pattern = declare_parameter<std::string>(
      "camera_info_topic_pattern", "/cameras/{camera_id}/depth/camera_info");

    rclcpp::QoS camera_qos(rclcpp::KeepLast(1));
    if (declare_parameter<bool>("camera_qos_reliable", false)) {
      camera_qos.reliable();
    } else {
      camera_qos.best_effort();
    }

    for (const auto & camera_id : camera_ids_) {
      images_.emplace(camera_id, ImageQueue(config_.queue_capacity));
      source_sequences_[camera_id] = 0u;
      calibrations_.emplace(camera_id, tsdf_esdf_msgs::msg::CameraCalibration());
      subscribeCameraDepth(
        camera_id, depth_region_topic_pattern, depth_frame_topic_pattern, depth_image_topic_pattern,
        camera_qos);
      subscribeCameraInfo(camera_id, info_topic_pattern, camera_qos);
    }
  }

  void subscribeCameraDepth(
    const std::string & camera_id, const std::string & region_pattern,
    const std::string & frame_pattern, const std::string & image_pattern,
    const rclcpp::QoS & camera_qos)
  {
    if (image_transport_ == "shm") {
      const auto region_topic = cameraTopic(region_pattern, camera_id);
      const auto frame_topic = cameraTopic(frame_pattern, camera_id);
      depth_shm_subscribers_.push_back(std::make_unique<rpp_camera_shm::ShmFrameSubscriber>(
        this, region_topic, frame_topic,
        [this, camera_id](
          const rpp_camera_msgs::msg::SharedMemoryFrame & frame,
          const rpp_camera_shm::ShmFrameView & view) {
          ingestDepthFrame(camera_id, frame, view);
        }));
      return;
    }
    const auto image_topic = cameraTopic(image_pattern, camera_id);
    if (image_transport_ == "compressed") {
      depth_image_subscribers_.push_back(image_transport::create_subscription(
        this, image_topic,
        [this, camera_id](sensor_msgs::msg::Image::ConstSharedPtr message) {
          ingestDepthImage(camera_id, message);
        },
        "compressedDepth", camera_qos.get_rmw_qos_profile()));
      return;
    }
    image_subscriptions_.push_back(create_subscription<sensor_msgs::msg::Image>(
      image_topic, camera_qos, [this, camera_id](sensor_msgs::msg::Image::ConstSharedPtr message) {
        ingestDepthImage(camera_id, message);
      }));
  }

  void subscribeCameraInfo(
    const std::string & camera_id, const std::string & info_topic_pattern,
    const rclcpp::QoS & camera_qos)
  {
    const auto info_topic = cameraTopic(info_topic_pattern, camera_id);
    calibration_subscriptions_.push_back(create_subscription<sensor_msgs::msg::CameraInfo>(
      info_topic, camera_qos,
      [this, camera_id](sensor_msgs::msg::CameraInfo::ConstSharedPtr message) {
        try {
          ++calibration_messages_received_;
          auto calibration =
            tsdf_esdf_ros::mapRosCameraInfo(*message, camera_id, config_.calibration_generation);
          if (depth_images_are_rectified_) {
            calibration.distortion_coefficients.clear();
          }
          calibrations_.at(camera_id) = std::move(calibration);
          cohort_.setCalibration(calibrations_.at(camera_id));
          tryFormCapture();
        } catch (const std::exception & error) {
          RCLCPP_WARN(get_logger(), "Rejected %s calibration: %s", camera_id.c_str(), error.what());
        }
      }));
  }

  tsdf_esdf_ros::LiveCameraConfiguration loadConfiguration()
  {
    tsdf_esdf_ros::LiveCameraConfiguration config;
    config.camera_ids = declare_parameter<std::vector<std::string>>(
      "camera_ids", {"front_yn", "front_yp", "back_yn", "back_yp"});
    // P0 does not own a field grid. These values satisfy the shared runtime
    // configuration validator; grid ownership remains exclusively in P1.
    config.grid_nx = 1u;
    config.grid_ny = 1u;
    config.grid_nz = 1u;
    config.voxel_size_m = 0.01f;
    config.tsdf_truncation_distance_m = 0.1f;
    config.depth_scale_m = 0.001f;
    config.cache_generation = 1u;
    config.max_skew_nanoseconds = durationParameter("max_skew_ms", 200.0);
    config.max_image_age_nanoseconds = durationParameter("max_image_age_ms", 1000.0);
    config.max_tf_age_nanoseconds = durationParameter("max_tf_age_ms", 500.0);
    config.queue_capacity =
      static_cast<std::uint32_t>(declare_parameter<std::int64_t>("queue_capacity", 4));
    config.prefer_newest_cohort = declare_parameter<bool>("prefer_newest_cohort", true);
    config.calibration_generation = generationParameter("calibration_generation", 1);
    config.provider_instance = declare_parameter<std::string>("provider_instance", "camera_rig");
    config.provider_instance_id = generationParameter("provider_instance_id", 1);
    config.provider_epoch = generationParameter("provider_epoch", 1);
    config.grid_frame_id = declare_parameter<std::string>("reference_frame_id", "base_link");
    config.validate();
    return config;
  }

  std::uint64_t durationParameter(const char * name, double default_ms)
  {
    const auto milliseconds = declare_parameter<double>(name, default_ms);
    if (!(milliseconds > 0.0)) {
      throw std::invalid_argument(std::string(name) + " must be positive");
    }
    return static_cast<std::uint64_t>(milliseconds * kMillisecondsToNanoseconds);
  }

  std::uint64_t generationParameter(const char * name, std::int64_t default_value)
  {
    const auto value = declare_parameter<std::int64_t>(name, default_value);
    if (value <= 0) {
      throw std::invalid_argument(std::string(name) + " must be positive");
    }
    return static_cast<std::uint64_t>(value);
  }

  void resetCaptureState()
  {
    ++active_provider_epoch_;
    for (auto & entry : images_) {
      entry.second.clear();
    }
    cohort_.reconnect();
    sequence_ = 0u;
    last_emitted_stamp_ns_ = 0u;
    startup_ready_ = false;
    for (auto & entry : source_sequences_) {
      entry.second = 0u;
    }
    latest_source_sequences_.clear();
  }

  bool checkStartupPrerequisites()
  {
    if (calibrations_.size() != camera_ids_.size()) {
      return false;
    }
    for (const auto & camera_id : camera_ids_) {
      if (images_.at(camera_id).empty()) {
        return false;
      }
      const auto & image = images_.at(camera_id).front().payload;
      const auto calibration = calibrations_.find(camera_id);
      if (
        calibration == calibrations_.end() || calibration->second.width != image->width ||
        calibration->second.height != image->height) {
        return false;
      }
      try {
        tf_buffer_.lookupTransform(
          config_.grid_frame_id, image->header.frame_id, image->header.stamp,
          rclcpp::Duration::from_seconds(0.0));
      } catch (const std::exception & error) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), kWarningThrottleMs,
          "startup TF unavailable: target=%s source=%s camera=%s "
          "stamp=%u.%09u error=%s",
          config_.grid_frame_id.c_str(), image->header.frame_id.c_str(), camera_id.c_str(),
          image->header.stamp.sec, image->header.stamp.nanosec, error.what());
        return false;
      }
    }
    return true;
  }

  bool lookupCohortTransforms(
    std::uint64_t capture_sequence, tsdf_esdf_ros::AcceptedCapture * accepted,
    std::vector<geometry_msgs::msg::TransformStamped> * capture_transforms)
  {
    accepted->tf_samples.clear();
    capture_transforms->clear();
    capture_transforms->reserve(accepted->images.size());
    for (const auto & sample : accepted->images) {
      try {
        const auto transform = tf_buffer_.lookupTransform(
          config_.grid_frame_id, sample.image.source_frame_id,
          rclcpp::Time(sample.image.source_stamp),
          rclcpp::Duration::from_seconds(kTfLookupTimeoutSec));
        capture_transforms->push_back(transform);
        accepted->tf_samples.push_back(tsdf_esdf_ros::mapTf2Transform(
          transform, config_.grid_frame_id, sample.image.source_frame_id, sample.image.source_stamp,
          config_.max_tf_age_nanoseconds, capture_sequence));
      } catch (const std::exception & error) {
        ++tf_rejections_;
        RCLCPP_WARN(
          get_logger(), "snapshot rejected sequence=%lu camera=%s: %s",
          static_cast<unsigned long>(capture_sequence), sample.camera_id.c_str(), error.what());
        return false;
      }
    }
    return true;
  }

  tsdf_esdf_msgs::msg::SnapshotManifest buildManifest(
    std::uint64_t capture_sequence, tsdf_esdf_ros::AcceptedCapture * accepted,
    const std::vector<geometry_msgs::msg::TransformStamped> & capture_transforms) const
  {
    tsdf_esdf_msgs::msg::SnapshotManifest manifest;
    manifest.schema_version = 1u;
    manifest.pool_uuid =
      config_.provider_instance + "_epoch_" + std::to_string(active_provider_epoch_);
    auto & provenance = manifest.provenance;
    provenance.provider_instance_id = config_.provider_instance_id;
    provenance.rig_id = config_.provider_instance;
    provenance.capture_sequence = capture_sequence;
    provenance.capture_sequence_epoch = active_provider_epoch_;
    provenance.first_source_stamp = accepted->images.front().image.source_stamp;
    provenance.last_source_stamp = accepted->images.front().image.source_stamp;
    for (const auto & image : accepted->images) {
      provenance.first_source_stamp =
        std::min(provenance.first_source_stamp, image.image.source_stamp, stampLess);
      provenance.last_source_stamp =
        std::max(provenance.last_source_stamp, image.image.source_stamp, stampLess);
    }
    provenance.capture_stamp = provenance.last_source_stamp;
    provenance.tf_snapshot_sequence = capture_sequence;
    provenance.calibration_generation = config_.calibration_generation;
    provenance.time_domain = "ROS_TIME";

    manifest.calibrations.reserve(accepted->calibrations.size());
    manifest.observations.reserve(accepted->images.size());
    for (std::size_t index = 0u; index < accepted->images.size(); ++index) {
      manifest.calibrations.push_back(std::move(accepted->calibrations[index]));
      tsdf_esdf_msgs::msg::CameraObservation observation;
      observation.camera_id = accepted->images[index].camera_id;
      observation.depth = std::move(accepted->images[index].image);
      observation.calibration_version = config_.calibration_generation;
      observation.depth_to_reference_transform = capture_transforms[index];
      manifest.observations.push_back(std::move(observation));
    }
    return manifest;
  }

  void tryFormCapture()
  {
    const auto pipeline_start = std::chrono::steady_clock::now();
    const auto now = static_cast<std::uint64_t>(get_clock()->now().nanoseconds());
    const auto minimum_arrival =
      now > config_.max_image_age_nanoseconds ? now - config_.max_image_age_nanoseconds : 0u;
    for (auto & entry : images_) {
      entry.second.dropStaleBefore(minimum_arrival);
    }
    if (update_mode_ == "latest_available") {
      tryFormLatestAvailableCapture(now);
      return;
    }
    if (!startup_ready_) {
      if (!checkStartupPrerequisites()) {
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), kWarningThrottleMs,
          "capture provider startup warmup: waiting for all camera "
          "images, calibrations, and source-time TF; no production "
          "captures counted");
        return;
      }
      startup_ready_ = true;
      RCLCPP_INFO(get_logger(), "capture provider startup warmup complete: entering RUNNING");
    }
    for (const auto & camera_id : camera_ids_) {
      if (images_.at(camera_id).empty() || calibrations_.find(camera_id) == calibrations_.end()) {
        return;
      }
    }

    std::vector<ImageQueue *> queues;
    queues.reserve(camera_ids_.size());
    for (const auto & camera_id : camera_ids_) {
      queues.push_back(&images_.at(camera_id));
    }
    tsdf_esdf_ros::MatchedCameraCohort<sensor_msgs::msg::Image::ConstSharedPtr> matched;
    const auto match_start = std::chrono::steady_clock::now();
    if (
      !matcher_.match(queues, &matched) ||
      matched.maximum_source_stamp_nanoseconds == last_emitted_stamp_ns_) {
      return;
    }
    const auto match_end = std::chrono::steady_clock::now();
    const auto integration_start_ns = static_cast<std::uint64_t>(get_clock()->now().nanoseconds());
    ++matched_cohorts_;

    const auto capture_sequence = ++sequence_;
    tsdf_esdf_ros::AcceptedCapture accepted;
    bool accepted_by_cohort = false;
    for (std::size_t index = 0u; index < camera_ids_.size(); ++index) {
      const auto & camera_id = camera_ids_[index];
      auto payload = tsdf_esdf_ros::mapRosDepthImage(
        *matched.samples[index].payload, camera_id, capture_sequence);
      accepted_by_cohort = cohort_.submit(
        camera_id, std::move(payload), active_provider_epoch_, capture_sequence, &accepted);
    }
    if (!accepted_by_cohort) {
      ++cohort_rejections_;
      RCLCPP_WARN(
        get_logger(), "capture cohort rejected sequence=%lu reason=%s",
        static_cast<unsigned long>(capture_sequence), cohort_.acceptance().lastRejection().c_str());
      return;
    }
    const auto mapping_end = std::chrono::steady_clock::now();

    accepted.minimum_source_stamp_nanoseconds = matched.minimum_source_stamp_nanoseconds;
    accepted.maximum_source_stamp_nanoseconds = matched.maximum_source_stamp_nanoseconds;
    accepted.measured_skew_nanoseconds = matched.measured_skew_nanoseconds;
    std::vector<geometry_msgs::msg::TransformStamped> capture_transforms;
    if (!lookupCohortTransforms(capture_sequence, &accepted, &capture_transforms)) {
      return;
    }
    const auto tf_end = std::chrono::steady_clock::now();

    const auto manifest_build_start = std::chrono::steady_clock::now();
    const std::size_t camera_count = accepted.images.size();
    auto manifest = buildManifest(capture_sequence, &accepted, capture_transforms);
    const auto manifest_build_end = std::chrono::steady_clock::now();
    manifest.provenance.manifest_publish_stamp = get_clock()->now();
    manifest_publisher_->publish(std::move(manifest));
    const auto manifest_end = std::chrono::steady_clock::now();
    ++manifests_published_;
    last_emitted_stamp_ns_ = matched.maximum_source_stamp_nanoseconds;

    logCohortTelemetry(
      capture_sequence, camera_count, integration_start_ns, matched,
      accepted.measured_skew_nanoseconds, pipeline_start, match_start, match_end, mapping_end,
      tf_end, manifest_build_start, manifest_build_end, manifest_end);
  }

  void logCohortTelemetry(
    std::uint64_t capture_sequence, std::size_t camera_count, std::uint64_t integration_start_ns,
    const tsdf_esdf_ros::MatchedCameraCohort<sensor_msgs::msg::Image::ConstSharedPtr> & matched,
    std::uint64_t measured_skew_ns, const std::chrono::steady_clock::time_point & pipeline_start,
    const std::chrono::steady_clock::time_point & match_start,
    const std::chrono::steady_clock::time_point & match_end,
    const std::chrono::steady_clock::time_point & mapping_end,
    const std::chrono::steady_clock::time_point & tf_end,
    const std::chrono::steady_clock::time_point & manifest_build_start,
    const std::chrono::steady_clock::time_point & manifest_build_end,
    const std::chrono::steady_clock::time_point & manifest_end)
  {
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), telemetry_period_ms_,
      "P0 telemetry sequence=%lu cameras=%zu total_ms=%.3f "
      "match_ms=%.3f mapping_ms=%.3f tf_ms=%.3f manifest_ms=%.3f",
      static_cast<unsigned long>(capture_sequence), camera_count,
      durationMilliseconds(pipeline_start, manifest_end),
      durationMilliseconds(match_start, match_end), durationMilliseconds(match_end, mapping_end),
      durationMilliseconds(mapping_end, tf_end),
      durationMilliseconds(manifest_build_start, manifest_end));

    std::uint64_t maximum_source_age_ns = 0u;
    std::uint64_t maximum_queue_age_ns = 0u;
    for (const auto & sample : matched.samples) {
      maximum_source_age_ns = std::max(
        maximum_source_age_ns, integration_start_ns > sample.source_stamp_nanoseconds
                                 ? integration_start_ns - sample.source_stamp_nanoseconds
                                 : 0u);
      maximum_queue_age_ns = std::max(
        maximum_queue_age_ns, integration_start_ns > sample.arrival_stamp_nanoseconds
                                ? integration_start_ns - sample.arrival_stamp_nanoseconds
                                : 0u);
    }
    RCLCPP_DEBUG(
      get_logger(),
      "P0 timing sequence=%lu source_age_ms=%.1f queue_age_ms=%.1f "
      "skew_ms=%.1f match_ms=%.3f mapping_ms=%.3f tf_ms=%.3f "
      "manifest_build_ms=%.3f publish_ms=%.3f total_ms=%.3f",
      static_cast<unsigned long>(capture_sequence),
      static_cast<double>(maximum_source_age_ns) / kMillisecondsToNanoseconds,
      static_cast<double>(maximum_queue_age_ns) / kMillisecondsToNanoseconds,
      static_cast<double>(measured_skew_ns) / kMillisecondsToNanoseconds,
      durationMilliseconds(match_start, match_end), durationMilliseconds(match_end, mapping_end),
      durationMilliseconds(mapping_end, tf_end),
      durationMilliseconds(manifest_build_start, manifest_build_end),
      durationMilliseconds(manifest_build_end, manifest_end),
      durationMilliseconds(pipeline_start, manifest_end));
  }

  void tryFormLatestAvailableCapture(std::uint64_t now)
  {
    struct SelectedSample
    {
      std::string camera_id;
      const tsdf_esdf_ros::QueuedCameraSample<sensor_msgs::msg::Image::ConstSharedPtr> * sample;
    };
    std::vector<SelectedSample> selected;
    selected.reserve(camera_ids_.size());
    for (const auto & camera_id : camera_ids_) {
      const auto & queue = images_.at(camera_id);
      if (!queue.empty()) {
        selected.push_back({camera_id, &queue.back()});
      }
    }
    if (selected.size() < minimum_observation_count_) {
      return;
    }

    bool changed = false;
    for (const auto & entry : selected) {
      const auto previous = latest_source_sequences_.find(entry.camera_id);
      if (
        previous == latest_source_sequences_.end() ||
        previous->second != entry.sample->source_sequence) {
        changed = true;
        break;
      }
    }
    if (!changed) {
      return;
    }

    const auto capture_sequence = ++sequence_;
    tsdf_esdf_ros::AcceptedCapture accepted;
    accepted.provider_epoch = active_provider_epoch_;
    accepted.sequence = capture_sequence;
    std::vector<geometry_msgs::msg::TransformStamped> capture_transforms;
    capture_transforms.reserve(selected.size());
    for (const auto & entry : selected) {
      const auto calibration = calibrations_.find(entry.camera_id);
      if (
        calibration == calibrations_.end() ||
        calibration->second.width != entry.sample->payload->width ||
        calibration->second.height != entry.sample->payload->height) {
        return;
      }
      try {
        auto image = tsdf_esdf_ros::mapRosDepthImage(
          *entry.sample->payload, entry.camera_id, entry.sample->source_sequence);
        accepted.images.push_back({entry.camera_id, std::move(image)});
        accepted.calibrations.push_back(calibration->second);
        const auto transform = tf_buffer_.lookupTransform(
          config_.grid_frame_id, entry.sample->payload->header.frame_id,
          entry.sample->payload->header.stamp, rclcpp::Duration::from_seconds(kTfLookupTimeoutSec));
        capture_transforms.push_back(transform);
        accepted.tf_samples.push_back(tsdf_esdf_ros::mapTf2Transform(
          transform, config_.grid_frame_id, entry.sample->payload->header.frame_id,
          entry.sample->payload->header.stamp, config_.max_tf_age_nanoseconds, capture_sequence));
      } catch (const std::exception & error) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), kWarningThrottleMs, "latest snapshot omitted camera=%s: %s",
          entry.camera_id.c_str(), error.what());
        return;
      }
      const auto stamp = entry.sample->source_stamp_nanoseconds;
      if (
        accepted.minimum_source_stamp_nanoseconds == 0u ||
        stamp < accepted.minimum_source_stamp_nanoseconds) {
        accepted.minimum_source_stamp_nanoseconds = stamp;
      }
      accepted.maximum_source_stamp_nanoseconds =
        std::max(accepted.maximum_source_stamp_nanoseconds, stamp);
    }
    accepted.measured_skew_nanoseconds =
      accepted.maximum_source_stamp_nanoseconds - accepted.minimum_source_stamp_nanoseconds;

    auto manifest = buildManifest(capture_sequence, &accepted, capture_transforms);
    manifest.provenance.manifest_publish_stamp = get_clock()->now();
    manifest_publisher_->publish(std::move(manifest));
    ++manifests_published_;
    latest_source_sequences_.clear();
    for (const auto & entry : selected) {
      latest_source_sequences_[entry.camera_id] = entry.sample->source_sequence;
    }
    last_emitted_stamp_ns_ = accepted.maximum_source_stamp_nanoseconds;
    const auto source_age_ns = now > accepted.maximum_source_stamp_nanoseconds
                                 ? now - accepted.maximum_source_stamp_nanoseconds
                                 : 0u;
    RCLCPP_DEBUG(
      get_logger(), "latest snapshot sequence=%lu cameras=%zu age_ms=%.1f span_ms=%.1f",
      static_cast<unsigned long>(capture_sequence), selected.size(),
      static_cast<double>(source_age_ns) / kMillisecondsToNanoseconds,
      static_cast<double>(accepted.measured_skew_nanoseconds) / kMillisecondsToNanoseconds);
  }

  void logDiagnostics() const
  {
    std::string queue_state;
    for (const auto & camera_id : camera_ids_) {
      const auto & queue = images_.at(camera_id);
      const auto & counters = queue.counters();
      queue_state += camera_id + "=" + std::to_string(queue.size()) + "/" +
                     std::to_string(queue.capacity()) + "(in=" + std::to_string(counters.accepted) +
                     ",evict=" + std::to_string(counters.evicted) +
                     ",dup=" + std::to_string(counters.duplicates) +
                     ",order=" + std::to_string(counters.out_of_order) +
                     ",stale=" + std::to_string(counters.stale) +
                     ",bad=" + std::to_string(counters.invalid) + ") ";
    }
    RCLCPP_INFO(
      get_logger(),
      "capture diagnostics: images=%lu calibrations=%lu matched=%lu "
      "cohort_rejected=%lu tf_rejected=%lu manifests=%lu queues=[%s]",
      static_cast<unsigned long>(image_messages_received_),
      static_cast<unsigned long>(calibration_messages_received_),
      static_cast<unsigned long>(matched_cohorts_), static_cast<unsigned long>(cohort_rejections_),
      static_cast<unsigned long>(tf_rejections_), static_cast<unsigned long>(manifests_published_),
      queue_state.c_str());
  }

  // Convert one Z16 shared-memory depth slot into a ROS Image and enqueue it
  // through the same cohort path the DDS Image subscription used. The slot is
  // recycled by the producer, so pixels are copied out before returning.
  void ingestDepthFrame(
    const std::string & camera_id, const rpp_camera_msgs::msg::SharedMemoryFrame & frame,
    const rpp_camera_shm::ShmFrameView & view)
  {
    try {
      if (view.width == 0u || view.height == 0u || view.data == nullptr) {
        return;
      }
      const std::uint32_t natural_step = view.width * 2u;
      const std::uint32_t src_stride = view.stride >= natural_step ? view.stride : natural_step;
      if (static_cast<std::size_t>(src_stride) * view.height > view.size) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), kWarningThrottleMs,
          "%s depth slot too small: need %zu have %zu", camera_id.c_str(),
          static_cast<std::size_t>(src_stride) * view.height, view.size);
        return;
      }

      auto image = std::make_shared<sensor_msgs::msg::Image>();
      image->header.stamp = frame.header.stamp;
      image->header.frame_id = frame.header.frame_id.empty() ? camera_id : frame.header.frame_id;
      image->height = view.height;
      image->width = view.width;
      image->encoding = "16UC1";
      image->is_bigendian = 0u;
      image->step = natural_step;
      image->data.resize(static_cast<std::size_t>(natural_step) * view.height);
      for (std::uint32_t row = 0u; row < view.height; ++row) {
        std::memcpy(
          image->data.data() + static_cast<std::size_t>(row) * natural_step,
          view.data + static_cast<std::size_t>(row) * src_stride, natural_step);
      }

      enqueueDepthImage(camera_id, image);
    } catch (const std::exception & error) {
      RCLCPP_WARN(get_logger(), "Rejected %s depth frame: %s", camera_id.c_str(), error.what());
    }
  }

  // Image transport: the DDS message is queued as received, without copying
  // pixels. A missing frame_id is filled from camera_id, as in the SHM path.
  void ingestDepthImage(
    const std::string & camera_id, const sensor_msgs::msg::Image::ConstSharedPtr & message)
  {
    if (!hasDepthLayout(camera_id, *message)) {
      return;
    }
    if (message->header.frame_id.empty()) {
      auto image = std::make_shared<sensor_msgs::msg::Image>(*message);
      image->header.frame_id = camera_id;
      enqueueDepthImage(camera_id, image);
      return;
    }
    enqueueDepthImage(camera_id, message);
  }

  bool hasDepthLayout(const std::string & camera_id, const sensor_msgs::msg::Image & image)
  {
    if (image.encoding != "16UC1") {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), kWarningThrottleMs,
        "%s depth image rejected: encoding %s, expected 16UC1", camera_id.c_str(),
        image.encoding.c_str());
      return false;
    }
    const std::size_t required_bytes = static_cast<std::size_t>(image.step) * image.height;
    if (
      image.width == 0u || image.height == 0u || image.step < image.width * 2u ||
      (image.step % 2u) != 0u || image.data.size() < required_bytes) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), kWarningThrottleMs,
        "%s depth image rejected: layout %ux%u step=%u data=%zu", camera_id.c_str(), image.width,
        image.height, image.step, image.data.size());
      return false;
    }
    return true;
  }

  void enqueueDepthImage(
    const std::string & camera_id, const sensor_msgs::msg::Image::ConstSharedPtr & image)
  {
    try {
      ++image_messages_received_;
      tsdf_esdf_ros::QueuedCameraSample<sensor_msgs::msg::Image::ConstSharedPtr> sample;
      sample.payload = image;
      sample.source_stamp_nanoseconds = tsdf_esdf_ros::timeToNanoseconds(image->header.stamp);
      sample.arrival_stamp_nanoseconds =
        static_cast<std::uint64_t>(get_clock()->now().nanoseconds());
      sample.source_sequence = ++source_sequences_.at(camera_id);
      sample.provider_epoch = active_provider_epoch_;
      if (!images_.at(camera_id).push(sample)) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), kWarningThrottleMs,
          "rejected %s depth frame by queue: duplicate, out of order, "
          "invalid, or queue policy",
          camera_id.c_str());
      }
      tryFormCapture();
    } catch (const std::exception & error) {
      RCLCPP_WARN(get_logger(), "Rejected %s depth frame: %s", camera_id.c_str(), error.what());
    }
  }

  tsdf_esdf_ros::LiveCameraConfiguration config_;
  std::vector<std::string> camera_ids_;
  tsdf_esdf_ros::FourCameraLiveCohort cohort_;
  tsdf_esdf_ros::AsynchronousCameraMatcher<sensor_msgs::msg::Image::ConstSharedPtr> matcher_;
  std::uint64_t sequence_;
  std::uint64_t last_emitted_stamp_ns_;
  std::uint64_t active_provider_epoch_;
  bool startup_ready_{false};
  std::map<std::string, ImageQueue> images_;
  std::map<std::string, std::uint64_t> source_sequences_;
  std::map<std::string, tsdf_esdf_msgs::msg::CameraCalibration> calibrations_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr> image_subscriptions_;
  std::vector<image_transport::Subscriber> depth_image_subscribers_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr>
    calibration_subscriptions_;
  std::vector<std::unique_ptr<rpp_camera_shm::ShmFrameSubscriber>> depth_shm_subscribers_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Publisher<tsdf_esdf_msgs::msg::SnapshotManifest>::SharedPtr manifest_publisher_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reconnect_service_;
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;
  rclcpp::TimerBase::SharedPtr shutdown_timer_;
  std::int64_t run_duration_ms_{0};
  std::int64_t telemetry_period_ms_{1000};
  bool depth_images_are_rectified_{false};
  std::string update_mode_;
  std::string image_transport_;
  std::size_t minimum_observation_count_{1u};
  std::map<std::string, std::uint64_t> latest_source_sequences_;
  std::uint64_t image_messages_received_{0u};
  std::uint64_t calibration_messages_received_{0u};
  std::uint64_t matched_cohorts_{0u};
  std::uint64_t cohort_rejections_{0u};
  std::uint64_t tf_rejections_{0u};
  std::uint64_t manifests_published_{0u};
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SnapshotProviderNode>());
  rclcpp::shutdown();
  return 0;
}
