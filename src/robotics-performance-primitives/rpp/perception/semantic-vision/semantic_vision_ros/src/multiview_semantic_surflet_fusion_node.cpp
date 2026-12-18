// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cv_bridge/cv_bridge.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <semantic_vision_msgs/msg/multiview_object_hypothesis_array.hpp>
#include <semantic_vision_msgs/msg/multiview_object_track_array.hpp>
#include <semantic_vision_msgs/msg/semantic_surflet_array.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <set>
#include <sstream>
#include <std_msgs/msg/color_rgba.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "semantic_vision_core/multiview_base_geometry.h"
#include "semantic_vision_core/multiview_cohort_assembler.h"
#include "semantic_vision_core/multiview_convex_hull_3d.h"
#include "semantic_vision_core/multiview_e03_clique_extractor.h"
#include "semantic_vision_core/multiview_marker_retention.h"
#include "semantic_vision_core/multiview_object_hypothesis.h"
#include "semantic_vision_core/multiview_object_tracker.h"
#include "semantic_vision_core/multiview_point_voxel_grid.h"
#include "semantic_vision_core/multiview_semantic_candidate_graph.h"
#include "semantic_vision_core/semantic_surflet_geometry.h"

namespace semantic_vision
{
namespace
{

using SurfletArray = semantic_vision_msgs::msg::SemanticSurfletArray;
using Marker = visualization_msgs::msg::Marker;
using MarkerArray = visualization_msgs::msg::MarkerArray;
using MarkerPublisher = rclcpp::Publisher<MarkerArray>;
using HypothesisArray = semantic_vision_msgs::msg::MultiviewObjectHypothesisArray;
using HypothesisPublisher = rclcpp::Publisher<HypothesisArray>;
using TrackArray = semantic_vision_msgs::msg::MultiviewObjectTrackArray;
using TrackPublisher = rclcpp::Publisher<TrackArray>;

struct HypothesisMarkerPublishers
{
  MarkerPublisher::SharedPtr labels;
  MarkerPublisher::SharedPtr member_links;
  MarkerPublisher::SharedPtr pooled_points;
  MarkerPublisher::SharedPtr centroids;
  MarkerPublisher::SharedPtr medians;
  MarkerPublisher::SharedPtr pca_frames;
  MarkerPublisher::SharedPtr base_frames;
  MarkerPublisher::SharedPtr aabbs;
  MarkerPublisher::SharedPtr obbs;
  MarkerPublisher::SharedPtr hulls;
  MarkerPublisher::SharedPtr ambiguity;
  MarkerPublisher::SharedPtr voxel_surfaces;
  MarkerPublisher::SharedPtr voxel_wireframes;
};

struct TrackMarkerPublishers
{
  MarkerPublisher::SharedPtr labels;
  MarkerPublisher::SharedPtr obbs;
  MarkerPublisher::SharedPtr base_frames;
  MarkerPublisher::SharedPtr voxel_surfaces;
  MarkerPublisher::SharedPtr voxel_wireframes;
  MarkerPublisher::SharedPtr lifecycle;
};

std_msgs::msg::ColorRGBA color(float red, float green, float blue, float alpha)
{
  std_msgs::msg::ColorRGBA output;
  output.r = red;
  output.g = green;
  output.b = blue;
  output.a = alpha;
  return output;
}

std::string snake_case_label(const std::string & value)
{
  std::string output;
  output.reserve(value.size());
  bool previous_was_separator = true;
  for (const unsigned char character : value) {
    if (std::isalnum(character)) {
      output.push_back(static_cast<char>(std::tolower(character)));
      previous_was_separator = false;
    } else if (!previous_was_separator) {
      output.push_back('_');
      previous_was_separator = true;
    }
  }
  if (!output.empty() && output.back() == '_') {
    output.pop_back();
  }
  return output;
}

std_msgs::msg::ColorRGBA camera_color(const std::string & camera_id, float alpha)
{
  std::uint32_t hash = 2166136261U;
  for (const unsigned char character : camera_id) {
    hash ^= static_cast<std::uint32_t>(character);
    hash *= 16777619U;
  }
  switch (hash % 4U) {
    case 0U:
      return color(0.10F, 0.78F, 0.95F, alpha);
    case 1U:
      return color(0.90F, 0.30F, 0.82F, alpha);
    case 2U:
      return color(1.00F, 0.60F, 0.12F, alpha);
    default:
      return color(0.30F, 0.88F, 0.40F, alpha);
  }
}

geometry_msgs::msg::Point point(const cv::Vec3d & value)
{
  geometry_msgs::msg::Point output;
  output.x = value[0];
  output.y = value[1];
  output.z = value[2];
  return output;
}

Pose3d pose3d(const geometry_msgs::msg::Pose & value)
{
  Pose3d output;
  output.position = cv::Vec3d(value.position.x, value.position.y, value.position.z);
  output.orientation =
    cv::Vec4d(value.orientation.x, value.orientation.y, value.orientation.z, value.orientation.w);
  return output;
}

RigidTransform3d rigid_transform(const geometry_msgs::msg::TransformStamped & message)
{
  const auto & quaternion = message.transform.rotation;
  const double norm = std::sqrt(
    quaternion.x * quaternion.x + quaternion.y * quaternion.y + quaternion.z * quaternion.z +
    quaternion.w * quaternion.w);
  if (!(norm > 0.0)) {
    throw std::runtime_error("TF quaternion has zero norm");
  }
  const double x = quaternion.x / norm;
  const double y = quaternion.y / norm;
  const double z = quaternion.z / norm;
  const double w = quaternion.w / norm;
  RigidTransform3d output;
  output.rotation = cv::Matx33d(
    1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w),
    2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w),
    2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y));
  output.translation = cv::Vec3d(
    message.transform.translation.x, message.transform.translation.y,
    message.transform.translation.z);
  return output;
}

std::uint32_t fnv1a(const std::string & text)
{
  std::uint32_t value = 2166136261U;
  for (const unsigned char character : text) {
    value ^= static_cast<std::uint32_t>(character);
    value *= 16777619U;
  }
  return value;
}

int marker_id(const BaseFrameSemanticSurflet & surflet)
{
  const std::string identity =
    surflet.identity.camera_id + ":" + std::to_string(surflet.identity.observation_id);
  return static_cast<int>(fnv1a(identity) & 0x7fffffffU);
}

std_msgs::msg::ColorRGBA hull_color(const BaseFrameSemanticSurflet & surflet, float alpha)
{
  const float hue = static_cast<float>(marker_id(surflet) % 360) / 60.0F;
  const int sector = static_cast<int>(std::floor(hue)) % 6;
  const float fraction = hue - std::floor(hue);
  const float value = 1.0F;
  const float minimum = 0.18F;
  const float rising = minimum + (value - minimum) * fraction;
  const float falling = value - (value - minimum) * fraction;
  switch (sector) {
    case 0:
      return color(value, rising, minimum, alpha);
    case 1:
      return color(falling, value, minimum, alpha);
    case 2:
      return color(minimum, value, rising, alpha);
    case 3:
      return color(minimum, falling, value, alpha);
    case 4:
      return color(rising, minimum, value, alpha);
    default:
      return color(value, minimum, falling, alpha);
  }
}

int hypothesis_marker_id(const MultiviewObjectHypothesis & hypothesis)
{
  return static_cast<int>(hypothesis.hypothesis_hash & 0x7fffffffU);
}

std_msgs::msg::ColorRGBA hypothesis_color(const MultiviewObjectHypothesis & hypothesis, float alpha)
{
  const float hue = static_cast<float>(hypothesis.hypothesis_hash % 360U) / 60.0F;
  const int sector = static_cast<int>(std::floor(hue)) % 6;
  const float fraction = hue - std::floor(hue);
  const float low = 0.20F;
  const float rising = low + (1.0F - low) * fraction;
  const float falling = 1.0F - (1.0F - low) * fraction;
  switch (sector) {
    case 0:
      return color(1.0F, rising, low, alpha);
    case 1:
      return color(falling, 1.0F, low, alpha);
    case 2:
      return color(low, 1.0F, rising, alpha);
    case 3:
      return color(low, falling, 1.0F, alpha);
    case 4:
      return color(rising, low, 1.0F, alpha);
    default:
      return color(1.0F, low, falling, alpha);
  }
}

cv::Vec4d rotation_quaternion(const cv::Matx33d & rotation)
{
  cv::Vec4d quaternion;
  const double trace = rotation(0, 0) + rotation(1, 1) + rotation(2, 2);
  if (trace > 0.0) {
    const double scale = 2.0 * std::sqrt(trace + 1.0);
    quaternion = cv::Vec4d(
      (rotation(2, 1) - rotation(1, 2)) / scale, (rotation(0, 2) - rotation(2, 0)) / scale,
      (rotation(1, 0) - rotation(0, 1)) / scale, 0.25 * scale);
  } else if (rotation(0, 0) > rotation(1, 1) && rotation(0, 0) > rotation(2, 2)) {
    const double scale = 2.0 * std::sqrt(1.0 + rotation(0, 0) - rotation(1, 1) - rotation(2, 2));
    quaternion = cv::Vec4d(
      0.25 * scale, (rotation(0, 1) + rotation(1, 0)) / scale,
      (rotation(0, 2) + rotation(2, 0)) / scale, (rotation(2, 1) - rotation(1, 2)) / scale);
  } else if (rotation(1, 1) > rotation(2, 2)) {
    const double scale = 2.0 * std::sqrt(1.0 + rotation(1, 1) - rotation(0, 0) - rotation(2, 2));
    quaternion = cv::Vec4d(
      (rotation(0, 1) + rotation(1, 0)) / scale, 0.25 * scale,
      (rotation(1, 2) + rotation(2, 1)) / scale, (rotation(0, 2) - rotation(2, 0)) / scale);
  } else {
    const double scale = 2.0 * std::sqrt(1.0 + rotation(2, 2) - rotation(0, 0) - rotation(1, 1));
    quaternion = cv::Vec4d(
      (rotation(0, 2) + rotation(2, 0)) / scale, (rotation(1, 2) + rotation(2, 1)) / scale,
      0.25 * scale, (rotation(1, 0) - rotation(0, 1)) / scale);
  }
  return quaternion * (1.0 / cv::norm(quaternion));
}

bool point_less(const cv::Vec3d & first, const cv::Vec3d & second)
{
  if (first[0] != second[0]) {
    return first[0] < second[0];
  }
  if (first[1] != second[1]) {
    return first[1] < second[1];
  }
  return first[2] < second[2];
}

std::array<double, 6> hull_edge_key(const cv::Vec3d & first, const cv::Vec3d & second)
{
  const bool first_is_lower = point_less(first, second);
  const cv::Vec3d & lower = first_is_lower ? first : second;
  const cv::Vec3d & upper = first_is_lower ? second : first;
  return {lower[0], lower[1], lower[2], upper[0], upper[1], upper[2]};
}

Marker base_marker(
  const std_msgs::msg::Header & header, const BaseFrameSemanticSurflet & surflet,
  const std::string & suffix, int type)
{
  Marker marker;
  marker.header = header;
  marker.ns = surflet.identity.camera_id + "/" + surflet.class_name + "/" + suffix;
  marker.id = marker_id(surflet);
  marker.type = type;
  marker.action = Marker::ADD;
  marker.pose.orientation.w = 1.0;
  return marker;
}

void append_box_lines(const std::array<cv::Vec3d, 8> & corners, Marker & marker)
{
  constexpr std::array<std::array<int, 2>, 12> kEdges{{
    {{0, 1}},
    {{1, 3}},
    {{3, 2}},
    {{2, 0}},
    {{4, 5}},
    {{5, 7}},
    {{7, 6}},
    {{6, 4}},
    {{0, 4}},
    {{1, 5}},
    {{2, 6}},
    {{3, 7}},
  }};
  for (const auto & edge : kEdges) {
    marker.points.push_back(point(corners[static_cast<std::size_t>(edge[0])]));
    marker.points.push_back(point(corners[static_cast<std::size_t>(edge[1])]));
  }
}

std::int64_t steady_time_ms()
{
  return std::chrono::duration_cast<std::chrono::milliseconds>(
           std::chrono::steady_clock::now().time_since_epoch())
    .count();
}

std::uint64_t fallback_cohort_id(const SurfletArray & message)
{
  const std::uint64_t seconds =
    static_cast<std::uint64_t>(std::max<std::int32_t>(message.header.stamp.sec, 0));
  const std::uint64_t nanoseconds = message.header.stamp.nanosec;
  return (1ULL << 63U) | ((seconds * 1000000000ULL + nanoseconds) & ~(1ULL << 63U));
}

}  // namespace

class MultiviewSemanticSurfletFusionNode final : public rclcpp::Node
{
public:
  MultiviewSemanticSurfletFusionNode() : Node("multiview_semantic_surflet_fusion_node")
  {
    base_frame_id_ = declare_parameter<std::string>("base_frame_id", "panda_umi_panda_base_link");
    camera_ids_ =
      declare_parameter<std::vector<std::string>>("camera_ids", std::vector<std::string>{});
    surflet_topics_ =
      declare_parameter<std::vector<std::string>>("surflet_topics", std::vector<std::string>{});
    publish_debug_topics_ = declare_parameter<bool>("publish_debug_topics", false);
    publish_unknown_hypotheses_ = declare_parameter<bool>("publish_unknown_hypotheses", false);
    const std::int64_t wait_timeout_ms =
      declare_parameter<std::int64_t>("cohort_wait_timeout_ms", 5000);
    camera_expiry_minimum_ms_ = declare_parameter<std::int64_t>("camera_expiry_minimum_ms", 5000);
    stability_ms_ = declare_parameter<std::int64_t>("stability_ms", 1000);
    aabb_line_width_m_ = declare_parameter<double>("aabb_line_width_m", 0.0005);
    obb_line_width_m_ = declare_parameter<double>("obb_line_width_m", 0.0008);
    const std::int64_t track_confirmation_observations =
      declare_parameter<std::int64_t>("track_confirmation_observations", 2);
    const double track_maximum_match_distance_m =
      declare_parameter<double>("track_max_match_distance_m", 0.20);
    const std::int64_t track_coast_timeout_ms =
      declare_parameter<std::int64_t>("track_coast_timeout_ms", 3000);
    if (
      stability_ms_ < 0 || stability_ms_ > 10000 || camera_expiry_minimum_ms_ < 5000 ||
      camera_expiry_minimum_ms_ > 60000 || !(aabb_line_width_m_ > 0.0) ||
      !(obb_line_width_m_ > 0.0) || !std::isfinite(aabb_line_width_m_) ||
      !std::isfinite(obb_line_width_m_) || track_confirmation_observations <= 0 ||
      track_confirmation_observations >
        static_cast<std::int64_t>(std::numeric_limits<std::uint32_t>::max()) ||
      !(track_maximum_match_distance_m > 0.0) || !std::isfinite(track_maximum_match_distance_m) ||
      track_coast_timeout_ms < 0) {
      throw std::runtime_error("invalid stabilization or marker parameters");
    }
    MultiviewObjectTrackerConfig tracker_config;
    tracker_config.confirmation_observations =
      static_cast<std::uint32_t>(track_confirmation_observations);
    tracker_config.maximum_match_distance_m = track_maximum_match_distance_m;
    tracker_config.coast_timeout_ns = track_coast_timeout_ms * 1000000LL;
    object_tracker_ = std::make_unique<MultiviewObjectTracker>(tracker_config);
    if (
      camera_ids_.empty() || surflet_topics_.empty() ||
      camera_ids_.size() != surflet_topics_.size()) {
      throw std::runtime_error(
        "camera_ids and surflet_topics must be nonempty and have equal lengths");
    }
    for (std::size_t index = 0; index < camera_ids_.size(); ++index) {
      if (camera_ids_[index].empty() || surflet_topics_[index].empty()) {
        throw std::runtime_error("camera_ids and surflet_topics must not contain empty values");
      }
    }
    assembler_ = std::make_unique<MultiviewCohortAssembler>(camera_ids_, wait_timeout_ms);
    const Status assembler_status = assembler_->validate();
    if (!assembler_status.is_ok()) {
      throw std::runtime_error(assembler_status.message());
    }
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    if (publish_debug_topics_) {
      points_publisher_ = marker_publisher("markers/l01_base/points");
      aabbs_publisher_ = marker_publisher("markers/l01_base/aabbs");
      obbs_publisher_ = marker_publisher("markers/l01_base/obbs");
      centroids_publisher_ = marker_publisher("markers/l01_base/centroids");
      medians_publisher_ = marker_publisher("markers/l01_base/medians");
      frames_publisher_ = marker_publisher("markers/l01_base/frames");
      status_publisher_ = marker_publisher("markers/l01_base/status");
      e00_remote_edges_publisher_ = marker_publisher("markers/graph/e00_remote_candidates");
      e01_extent_near_edges_publisher_ =
        marker_publisher("markers/graph/e01_extent_near_candidates");
      e02_obb_contact_edges_publisher_ = marker_publisher("markers/graph/e02_obb_contact");
      e03_convex_hull_contact_edges_publisher_ =
        marker_publisher("markers/graph/e03_convex_hull_contact");
      e03_convex_hulls_publisher_ = marker_publisher("markers/graph/e03_e02_convex_hulls");
      known_hypothesis_publishers_ = hypothesis_marker_publishers("markers/hypotheses/known");
      unknown_hypothesis_publishers_ = hypothesis_marker_publishers("markers/hypotheses/unknown");
      track_marker_publishers_.labels = marker_publisher("markers/tracks/labels");
      track_marker_publishers_.obbs = marker_publisher("markers/tracks/obbs");
      track_marker_publishers_.base_frames = marker_publisher("markers/tracks/base_aligned_frames");
      track_marker_publishers_.voxel_surfaces = marker_publisher("markers/tracks/voxels/surfaces");
      track_marker_publishers_.voxel_wireframes =
        marker_publisher("markers/tracks/voxels/wireframes");
      track_marker_publishers_.lifecycle = marker_publisher("markers/tracks/lifecycle");
    }
    hypotheses_publisher_ = create_publisher<HypothesisArray>(
      "/multiview_semantic_surflet_fusion/hypotheses", rclcpp::QoS(1).reliable());
    if (publish_unknown_hypotheses_) {
      unknown_hypotheses_publisher_ = create_publisher<HypothesisArray>(
        "/multiview_semantic_surflet_fusion/unknown_hypotheses", rclcpp::QoS(1).reliable());
    }
    tracks_publisher_ = create_publisher<TrackArray>(
      "/multiview_semantic_surflet_fusion/tracks", rclcpp::QoS(1).reliable());
    reset_tracks_service_ = create_service<std_srvs::srv::Trigger>(
      "/multiview_semantic_surflet_fusion/reset_tracks",
      [this](
        const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr response) {
        object_tracker_->reset();
        response->success = true;
        response->message =
          "tracks reset; tracking epoch=" + std::to_string(object_tracker_->tracking_epoch());
      });
    const rclcpp::QoS input_qos = rclcpp::QoS(1).reliable().durability_volatile();
    for (std::size_t index = 0; index < camera_ids_.size(); ++index) {
      const std::string camera_id = camera_ids_[index];
      subscriptions_.push_back(create_subscription<SurfletArray>(
        surflet_topics_[index], input_qos, [this, camera_id](SurfletArray::ConstSharedPtr message) {
          on_surflet_array(camera_id, std::move(message));
        }));
    }
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() { on_timer(); });
    last_stable_render_ms_ = steady_time_ms();
    startup_time_ms_ = last_stable_render_ms_;
    parameter_callback_handle_ =
      add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter> & parameters) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const rclcpp::Parameter & parameter : parameters) {
          if (parameter.get_name() != "stability_ms") {
            continue;
          }
          if (
            parameter.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER ||
            parameter.as_int() < 0 || parameter.as_int() > 10000) {
            result.successful = false;
            result.reason = "stability_ms must be an integer from 0 to 10000";
            return result;
          }
          stability_ms_ = parameter.as_int();
          RCLCPP_INFO(
            get_logger(), "stability_ms updated live to %ld", static_cast<long>(stability_ms_));
        }
        return result;
      });
    RCLCPP_INFO(
      get_logger(), "W02/W03 graph E00-E03 ready: base=%s cameras=%zu stability_ms=%ld",
      base_frame_id_.c_str(), camera_ids_.size(), static_cast<long>(stability_ms_));
  }

private:
  struct CameraFreshness
  {
    std::int64_t last_arrival_ms = 0;
    double interval_ewma_ms = 0.0;
    bool interval_ready = false;
    bool stale = false;
  };

  MarkerPublisher::SharedPtr marker_publisher(const std::string & suffix)
  {
    return create_publisher<MarkerArray>(
      "/multiview_semantic_surflet_fusion/" + suffix, rclcpp::QoS(2).reliable().transient_local());
  }

  HypothesisMarkerPublishers hypothesis_marker_publishers(const std::string & prefix)
  {
    HypothesisMarkerPublishers publishers;
    publishers.labels = marker_publisher(prefix + "/labels");
    publishers.member_links = marker_publisher(prefix + "/member_links");
    publishers.pooled_points = marker_publisher(prefix + "/pooled_points");
    publishers.centroids = marker_publisher(prefix + "/centroids");
    publishers.medians = marker_publisher(prefix + "/geometric_medians");
    publishers.pca_frames = marker_publisher(prefix + "/pca_frames");
    publishers.base_frames = marker_publisher(prefix + "/base_aligned_frames");
    publishers.aabbs = marker_publisher(prefix + "/aabbs");
    publishers.obbs = marker_publisher(prefix + "/obbs");
    publishers.hulls = marker_publisher(prefix + "/convex_hulls");
    publishers.ambiguity = marker_publisher(prefix + "/ambiguity");
    publishers.voxel_surfaces = marker_publisher(prefix + "/voxels/surfaces");
    publishers.voxel_wireframes = marker_publisher(prefix + "/voxels/wireframes");
    return publishers;
  }

  void on_surflet_array(const std::string & camera_id, SurfletArray::ConstSharedPtr message)
  {
    if (message->stream_id != camera_id) {
      RCLCPP_ERROR(
        get_logger(), "Camera identity mismatch: subscription=%s message=%s", camera_id.c_str(),
        message->stream_id.c_str());
      return;
    }
    if (
      active_profile_generation_ != 0U &&
      message->profile_generation < active_profile_generation_) {
      RCLCPP_WARN(
        get_logger(), "Ignoring stale profile generation %lu from camera %s; active=%lu",
        static_cast<unsigned long>(message->profile_generation), camera_id.c_str(),
        static_cast<unsigned long>(active_profile_generation_));
      return;
    }
    if (message->profile_generation > active_profile_generation_) {
      if (active_profile_generation_ != 0U) {
        pending_messages_.clear();
        latest_messages_.clear();
        assembler_->reset();
        object_tracker_->reset();
        has_rendered_full_snapshot_ = false;
        RCLCPP_INFO(
          get_logger(),
          "Profile generation advanced from %lu to %lu; flushed cohorts and reset tracking",
          static_cast<unsigned long>(active_profile_generation_),
          static_cast<unsigned long>(message->profile_generation));
      }
      active_profile_generation_ = message->profile_generation;
    }
    record_camera_arrival(camera_id, steady_time_ms());
    latest_messages_[camera_id] = message;
    const std::uint64_t cohort_id =
      message->capture_cohort_id == 0U ? fallback_cohort_id(*message) : message->capture_cohort_id;
    bool accepted = false;
    std::vector<FinalizedMultiviewCohort> finalized;
    const Status status =
      assembler_->add(cohort_id, camera_id, steady_time_ms(), accepted, finalized);
    if (!status.is_ok()) {
      RCLCPP_ERROR(get_logger(), "%s", status.message().c_str());
      return;
    }
    if (accepted) {
      pending_messages_[cohort_id][camera_id] = std::move(message);
    }
    for (const FinalizedMultiviewCohort & cohort : finalized) {
      process_cohort(cohort);
    }
  }

  void record_camera_arrival(const std::string & camera_id, std::int64_t arrival_ms)
  {
    CameraFreshness & freshness = camera_freshness_[camera_id];
    if (freshness.last_arrival_ms > 0 && arrival_ms > freshness.last_arrival_ms) {
      const double interval_ms = static_cast<double>(arrival_ms - freshness.last_arrival_ms);
      freshness.interval_ewma_ms = freshness.interval_ready
                                     ? 0.8 * freshness.interval_ewma_ms + 0.2 * interval_ms
                                     : interval_ms;
      freshness.interval_ready = true;
    }
    freshness.last_arrival_ms = arrival_ms;
    freshness.stale = false;
  }

  void expire_stalled_cameras(std::int64_t current_time_ms)
  {
    for (const std::string & camera_id : camera_ids_) {
      CameraFreshness & freshness = camera_freshness_[camera_id];
      if (freshness.last_arrival_ms <= 0 || freshness.stale) {
        continue;
      }
      const std::int64_t stale_minimum_ms =
        std::max<std::int64_t>(camera_expiry_minimum_ms_, 2 * stability_ms_);
      const std::int64_t stale_maximum_ms = std::max<std::int64_t>(15000, 5 * stability_ms_);
      const double adaptive_ms = freshness.interval_ready ? 3.0 * freshness.interval_ewma_ms
                                                          : static_cast<double>(stale_maximum_ms);
      const std::int64_t expiry_ms = static_cast<std::int64_t>(std::clamp(
        adaptive_ms, static_cast<double>(stale_minimum_ms), static_cast<double>(stale_maximum_ms)));
      if (current_time_ms - freshness.last_arrival_ms <= expiry_ms) {
        continue;
      }

      freshness.stale = true;
      latest_messages_.erase(camera_id);
      expire_camera_markers(camera_id);
      RCLCPP_WARN(
        get_logger(), "Camera %s expired after %ld ms without a surflet array", camera_id.c_str(),
        static_cast<long>(expiry_ms));
    }
  }

  void expire_camera_markers(const std::string & camera_id)
  {
    if (!publish_debug_topics_) {
      return;
    }
    rendering_updated_camera_id_ = camera_id;
    rendering_force_expire_camera_ = true;
    publish_markers(points_publisher_, MarkerArray(), point_retention_);
    publish_markers(aabbs_publisher_, MarkerArray(), aabb_retention_);
    publish_markers(obbs_publisher_, MarkerArray(), obb_retention_);
    publish_markers(centroids_publisher_, MarkerArray(), centroid_retention_);
    publish_markers(medians_publisher_, MarkerArray(), median_retention_);
    publish_markers(frames_publisher_, MarkerArray(), frame_retention_);
    rendering_updated_camera_id_.clear();
    rendering_force_expire_camera_ = false;
  }

  void on_timer()
  {
    const std::int64_t current_time_ms = steady_time_ms();
    for (const FinalizedMultiviewCohort & cohort : assembler_->expire(current_time_ms)) {
      process_cohort(cohort);
    }
    expire_stalled_cameras(current_time_ms);
    const std::int64_t startup_fallback_ms = std::max<std::int64_t>(5000, 2 * stability_ms_);
    const bool presentation_ready =
      latest_messages_.size() == camera_ids_.size() ||
      ((has_rendered_full_snapshot_ || current_time_ms - startup_time_ms_ >= startup_fallback_ms) &&
       !latest_messages_.empty());
    if (presentation_ready && current_time_ms - last_stable_render_ms_ >= stability_ms_) {
      FinalizedMultiviewCohort stable_cohort;
      stable_cohort.cohort_id = (1ULL << 62U) | ++stable_snapshot_cycle_id_;
      for (const auto & entry : latest_messages_) {
        stable_cohort.camera_ids.push_back(entry.first);
      }
      for (const std::string & camera_id : camera_ids_) {
        if (latest_messages_.count(camera_id) == 0U) {
          stable_cohort.missing_camera_ids.push_back(camera_id);
        }
      }
      if (stable_cohort.camera_ids.size() == camera_ids_.size()) {
        stable_cohort.state = MultiviewCohortState::kComplete;
      } else if (stable_cohort.camera_ids.size() == 3U) {
        stable_cohort.state = MultiviewCohortState::kPartial3;
      } else if (stable_cohort.camera_ids.size() == 2U) {
        stable_cohort.state = MultiviewCohortState::kPartial2;
      } else {
        stable_cohort.state = MultiviewCohortState::kSingleViewPartial;
      }
      pending_messages_[stable_cohort.cohort_id] = latest_messages_;
      process_cohort(stable_cohort, true);
      if (stable_cohort.state == MultiviewCohortState::kComplete) {
        has_rendered_full_snapshot_ = true;
      }
    }
  }

  bool reconstruct_source(
    const SurfletArray & array, const semantic_vision_msgs::msg::SemanticSurflet & surflet,
    SourceFrameSemanticSurflet & output, std::string & error) const
  {
    output = SourceFrameSemanticSurflet();
    output.identity.cohort_id =
      array.capture_cohort_id == 0U ? fallback_cohort_id(array) : array.capture_cohort_id;
    output.identity.camera_id = array.stream_id;
    output.identity.observation_id = surflet.observation_id;
    output.identity.source_stamp_ns =
      static_cast<std::int64_t>(array.header.stamp.sec) * 1000000000LL +
      static_cast<std::int64_t>(array.header.stamp.nanosec);
    output.class_id = surflet.class_id;
    output.class_name = surflet.class_name;
    output.confidence = surflet.confidence;
    output.geometry_valid = surflet.geometry_valid;
    output.optical_frame_id = array.optical_frame_id;
    output.calibration_sha256 = array.calibration_sha256;
    output.calibration_epoch = array.calibration_epoch;
    output.arithmetic_centroid = cv::Vec3d(
      surflet.arithmetic_surface_centroid.x, surflet.arithmetic_surface_centroid.y,
      surflet.arithmetic_surface_centroid.z);
    output.geometric_median = cv::Vec3d(
      surflet.surface_geometric_median.x, surflet.surface_geometric_median.y,
      surflet.surface_geometric_median.z);
    output.pca_pose = pose3d(surflet.pca_pose);
    output.accepted_aabb.minimum = cv::Vec3d(
      surflet.accepted_surface_aabb_min.x, surflet.accepted_surface_aabb_min.y,
      surflet.accepted_surface_aabb_min.z);
    output.accepted_aabb.maximum = cv::Vec3d(
      surflet.accepted_surface_aabb_max.x, surflet.accepted_surface_aabb_max.y,
      surflet.accepted_surface_aabb_max.z);
    output.obb.pose = pose3d(surflet.obb_pose);
    output.obb.size = cv::Vec3d(surflet.obb_size.x, surflet.obb_size.y, surflet.obb_size.z);
    if (!surflet.geometry_valid) {
      error = "source geometry invalid";
      return false;
    }

    cv::Mat depth;
    cv::Mat rgb;
    try {
      depth =
        cv_bridge::toCvCopy(surflet.accepted_depth_patch, sensor_msgs::image_encodings::TYPE_16UC1)
          ->image;
      rgb = cv_bridge::toCvCopy(surflet.rgb_patch, sensor_msgs::image_encodings::RGB8)->image;
    } catch (const cv_bridge::Exception & exception) {
      error = exception.what();
      return false;
    }
    if (
      depth.size() != rgb.size() || depth.cols != static_cast<int>(surflet.roi_width) ||
      depth.rows != static_cast<int>(surflet.roi_height)) {
      error = "evidence patch dimensions are inconsistent";
      return false;
    }
    CameraCalibration calibration;
    calibration.width = static_cast<int>(array.camera_info.width);
    calibration.height = static_cast<int>(array.camera_info.height);
    calibration.fx = array.camera_info.k[0];
    calibration.fy = array.camera_info.k[4];
    calibration.cx = array.camera_info.k[2];
    calibration.cy = array.camera_info.k[5];
    const Status calibration_status = calibration.validate();
    if (!calibration_status.is_ok()) {
      error = calibration_status.message();
      return false;
    }
    output.accepted_points.reserve(
      static_cast<std::size_t>(std::max(surflet.accepted_image_area_px2, 1U)));
    for (int row = 0; row < depth.rows; ++row) {
      for (int column = 0; column < depth.cols; ++column) {
        const std::uint16_t depth_mm = depth.at<std::uint16_t>(row, column);
        if (depth_mm == 0U) {
          continue;
        }
        const float depth_m = 0.001F * static_cast<float>(depth_mm);
        const int source_column = surflet.roi_x + column;
        const int source_row = surflet.roi_y + row;
        if (
          source_column < 0 || source_row < 0 || source_column >= calibration.width ||
          source_row >= calibration.height) {
          continue;
        }
        SurfletPointSample sample;
        sample.position = calibration.project(source_column, source_row, depth_m);
        sample.source_column = static_cast<std::uint32_t>(source_column);
        sample.source_row = static_cast<std::uint32_t>(source_row);
        sample.rgb = rgb.at<cv::Vec3b>(row, column);
        output.accepted_points.push_back(sample);
      }
    }
    if (output.accepted_points.empty()) {
      error = "accepted point set is empty";
      return false;
    }
    return true;
  }

  std_msgs::msg::Header marker_header() const
  {
    std_msgs::msg::Header header;
    header.stamp = now();
    header.frame_id = base_frame_id_;
    return header;
  }

  std_msgs::msg::Header cohort_output_header(
    const std::map<std::string, SurfletArray::ConstSharedPtr> & messages) const
  {
    std::vector<std::int64_t> source_stamps_ns;
    source_stamps_ns.reserve(messages.size());
    for (const auto & entry : messages) {
      source_stamps_ns.push_back(
        static_cast<std::int64_t>(entry.second->header.stamp.sec) * 1000000000LL +
        static_cast<std::int64_t>(entry.second->header.stamp.nanosec));
    }
    std::int64_t newest_stamp_ns = 0;
    const Status status = newest_accepted_timestamp(source_stamps_ns, newest_stamp_ns);
    if (!status.is_ok()) {
      throw std::runtime_error(status.message());
    }
    std_msgs::msg::Header header;
    header.stamp.sec = static_cast<std::int32_t>(newest_stamp_ns / 1000000000LL);
    header.stamp.nanosec = static_cast<std::uint32_t>(newest_stamp_ns % 1000000000LL);
    header.frame_id = base_frame_id_;
    return header;
  }

  Marker points_marker(
    const std_msgs::msg::Header & header, const BaseFrameSemanticSurflet & surflet) const
  {
    Marker marker = base_marker(header, surflet, "accepted_points", Marker::POINTS);
    marker.scale.x = 0.003;
    marker.scale.y = 0.003;
    marker.points.reserve(surflet.accepted_points.size());
    marker.colors.reserve(surflet.accepted_points.size());
    for (const SurfletPointSample & sample : surflet.accepted_points) {
      marker.points.push_back(point(sample.position));
      marker.colors.push_back(color(
        static_cast<float>(sample.rgb[0]) / 255.0F, static_cast<float>(sample.rgb[1]) / 255.0F,
        static_cast<float>(sample.rgb[2]) / 255.0F, 0.92F));
    }
    return marker;
  }

  Marker aabb_marker(
    const std_msgs::msg::Header & header, const BaseFrameSemanticSurflet & surflet) const
  {
    Marker marker = base_marker(header, surflet, "base_aabb", Marker::LINE_LIST);
    marker.scale.x = aabb_line_width_m_;
    marker.color = camera_color(surflet.identity.camera_id, 0.75F);
    append_box_lines(axis_aligned_box_corners(surflet.enclosing_aabb), marker);
    return marker;
  }

  Marker obb_marker(
    const std_msgs::msg::Header & header, const BaseFrameSemanticSurflet & surflet) const
  {
    Marker marker = base_marker(header, surflet, "base_obb", Marker::LINE_LIST);
    marker.scale.x = obb_line_width_m_;
    marker.color = camera_color(surflet.identity.camera_id, 1.0F);
    append_box_lines(oriented_box_corners(surflet.obb), marker);
    return marker;
  }

  Marker center_marker(
    const std_msgs::msg::Header & header, const BaseFrameSemanticSurflet & surflet,
    bool median) const
  {
    Marker marker = base_marker(
      header, surflet, median ? "geometric_median" : "arithmetic_centroid",
      median ? Marker::CUBE : Marker::SPHERE);
    marker.pose.position = point(median ? surflet.geometric_median : surflet.arithmetic_centroid);
    marker.scale.x = median ? 0.018 : 0.022;
    marker.scale.y = marker.scale.x;
    marker.scale.z = marker.scale.x;
    marker.color = camera_color(surflet.identity.camera_id, median ? 0.90F : 1.0F);
    return marker;
  }

  Marker frame_marker(
    const std_msgs::msg::Header & header, const BaseFrameSemanticSurflet & surflet) const
  {
    Marker marker = base_marker(header, surflet, "pca_frame", Marker::LINE_LIST);
    marker.scale.x = 0.006;
    const OrientedBox3d frame_box{surflet.pca_pose, cv::Vec3d(0.08, 0.08, 0.08)};
    const std::array<cv::Vec3d, 8> corners = oriented_box_corners(frame_box);
    const cv::Vec3d origin = surflet.pca_pose.position;
    const std::array<cv::Vec3d, 3> ends{{
      0.25 * (corners[1] + corners[3] + corners[5] + corners[7]),
      0.25 * (corners[2] + corners[3] + corners[6] + corners[7]),
      0.25 * (corners[4] + corners[5] + corners[6] + corners[7]),
    }};
    const std::array<std_msgs::msg::ColorRGBA, 3> colors{{
      color(1.0F, 0.15F, 0.15F, 1.0F),
      color(0.15F, 1.0F, 0.15F, 1.0F),
      color(0.15F, 0.45F, 1.0F, 1.0F),
    }};
    for (std::size_t axis = 0; axis < ends.size(); ++axis) {
      marker.points.push_back(point(origin));
      marker.points.push_back(point(ends[axis]));
      marker.colors.push_back(colors[axis]);
      marker.colors.push_back(colors[axis]);
    }
    return marker;
  }

  std::array<MarkerArray, 4> edge_level_markers(
    const std_msgs::msg::Header & header, const std::vector<BaseFrameSemanticSurflet> & surflets,
    const std::vector<MultiviewSemanticCandidateEdge> & edges) const
  {
    Marker remote;
    remote.header = header;
    remote.ns = "e00_remote_candidate";
    remote.id = 0;
    remote.type = Marker::LINE_LIST;
    remote.action = Marker::ADD;
    remote.pose.orientation.w = 1.0;
    remote.scale.x = 0.001;
    remote.color = color(1.0F, 0.36F, 0.10F, 0.56F);

    Marker extent_near = remote;
    extent_near.ns = "e01_extent_near_candidate";
    extent_near.scale.x = 0.002;
    extent_near.color = color(1.0F, 0.82F, 0.10F, 0.72F);

    Marker obb_contact = remote;
    obb_contact.ns = "e02_obb_contact";
    obb_contact.scale.x = 0.003;
    obb_contact.color = color(0.10F, 1.0F, 0.48F, 0.90F);

    Marker hull_contact = remote;
    hull_contact.ns = "e03_convex_hull_contact";
    hull_contact.scale.x = 0.004;
    hull_contact.color = color(0.10F, 0.48F, 1.0F, 0.82F);

    constexpr double dash_length_m = 0.002;
    constexpr double gap_length_m = 0.002;
    for (const MultiviewSemanticCandidateEdge & edge : edges) {
      const cv::Vec3d start = surflets[edge.first_surflet].arithmetic_centroid;
      const cv::Vec3d end = surflets[edge.second_surflet].arithmetic_centroid;
      if (edge.level == MultiviewEdgeLevel::kE03ConvexHullContact) {
        hull_contact.points.push_back(point(start));
        hull_contact.points.push_back(point(end));
        continue;
      }
      if (edge.level == MultiviewEdgeLevel::kE02ObbContact) {
        obb_contact.points.push_back(point(start));
        obb_contact.points.push_back(point(end));
        continue;
      }
      if (
        edge.level == MultiviewEdgeLevel::kE01ExtentNearCandidate ||
        edge.centroid_distance_m <= 0.0) {
        extent_near.points.push_back(point(start));
        extent_near.points.push_back(point(end));
        continue;
      }
      const cv::Vec3d direction = (end - start) / edge.centroid_distance_m;
      for (double offset_m = 0.0; offset_m < edge.centroid_distance_m;
           offset_m += dash_length_m + gap_length_m) {
        const double dash_end_m = std::min(offset_m + dash_length_m, edge.centroid_distance_m);
        remote.points.push_back(point(start + offset_m * direction));
        remote.points.push_back(point(start + dash_end_m * direction));
      }
    }
    std::array<MarkerArray, 4> markers;
    markers[0].markers.push_back(std::move(remote));
    markers[1].markers.push_back(std::move(extent_near));
    markers[2].markers.push_back(std::move(obb_contact));
    markers[3].markers.push_back(std::move(hull_contact));
    return markers;
  }

  std::map<std::size_t, std::vector<ConvexHullTriangle3d>> build_e02_convex_hulls(
    const std::vector<BaseFrameSemanticSurflet> & surflets,
    const std::vector<MultiviewSemanticCandidateEdge> & edges) const
  {
    std::set<std::size_t> participating_surflets;
    for (const MultiviewSemanticCandidateEdge & edge : edges) {
      if (edge.level == MultiviewEdgeLevel::kE02ObbContact) {
        participating_surflets.insert(edge.first_surflet);
        participating_surflets.insert(edge.second_surflet);
      }
    }
    std::map<std::size_t, std::vector<ConvexHullTriangle3d>> hulls;
    for (const std::size_t index : participating_surflets) {
      std::vector<ConvexHullTriangle3d> triangles;
      if (build_convex_hull_3d(surflets[index], triangles).is_ok()) {
        hulls[index] = std::move(triangles);
      }
    }
    return hulls;
  }

  void promote_e03_convex_hull_contacts(
    std::vector<MultiviewSemanticCandidateEdge> & edges,
    const std::map<std::size_t, std::vector<ConvexHullTriangle3d>> & hulls) const
  {
    for (MultiviewSemanticCandidateEdge & edge : edges) {
      if (edge.level != MultiviewEdgeLevel::kE02ObbContact) {
        continue;
      }
      const auto first = hulls.find(edge.first_surflet);
      const auto second = hulls.find(edge.second_surflet);
      if (
        first != hulls.end() && second != hulls.end() &&
        convex_hulls_intersect(first->second, second->second)) {
        edge.level = MultiviewEdgeLevel::kE03ConvexHullContact;
      }
    }
  }

  MarkerArray e02_convex_hull_markers(
    const std_msgs::msg::Header & header, const std::vector<BaseFrameSemanticSurflet> & surflets,
    const std::map<std::size_t, std::vector<ConvexHullTriangle3d>> & hulls) const
  {
    MarkerArray markers;
    Marker clear;
    clear.header = header;
    clear.action = Marker::DELETEALL;
    markers.markers.push_back(std::move(clear));

    for (const auto & entry : hulls) {
      const std::size_t index = entry.first;
      const BaseFrameSemanticSurflet & surflet = surflets[index];
      const std::vector<ConvexHullTriangle3d> & triangles = entry.second;
      Marker fill;
      fill.header = header;
      fill.ns = "e03_e02_qhull_facets";
      fill.id = marker_id(surflet);
      fill.type = Marker::TRIANGLE_LIST;
      fill.action = Marker::ADD;
      fill.pose.orientation.w = 1.0;
      fill.scale.x = 1.0;
      fill.scale.y = 1.0;
      fill.scale.z = 1.0;
      fill.color = hull_color(surflet, 0.50F);
      for (const ConvexHullTriangle3d & triangle : triangles) {
        fill.points.push_back(point(triangle[0]));
        fill.points.push_back(point(triangle[1]));
        fill.points.push_back(point(triangle[2]));
      }
      markers.markers.push_back(std::move(fill));

      std::set<std::array<double, 6>> unique_edges;
      for (const ConvexHullTriangle3d & triangle : triangles) {
        unique_edges.insert(hull_edge_key(triangle[0], triangle[1]));
        unique_edges.insert(hull_edge_key(triangle[1], triangle[2]));
        unique_edges.insert(hull_edge_key(triangle[2], triangle[0]));
      }
      Marker wireframe;
      wireframe.header = header;
      wireframe.ns = "e03_e02_qhull_wireframe";
      wireframe.id = marker_id(surflet);
      wireframe.type = Marker::LINE_LIST;
      wireframe.action = Marker::ADD;
      wireframe.pose.orientation.w = 1.0;
      wireframe.scale.x = 0.000375;
      wireframe.color = hull_color(surflet, 0.90F);
      for (const std::array<double, 6> & edge : unique_edges) {
        wireframe.points.push_back(point(cv::Vec3d(edge[0], edge[1], edge[2])));
        wireframe.points.push_back(point(cv::Vec3d(edge[3], edge[4], edge[5])));
      }
      markers.markers.push_back(std::move(wireframe));

      Marker label;
      label.header = header;
      label.ns = "e03_e02_qhull_labels";
      label.id = marker_id(surflet);
      label.type = Marker::TEXT_VIEW_FACING;
      label.action = Marker::ADD;
      label.pose.position =
        point(surflet.obb.pose.position + cv::Vec3d(0.0, 0.0, 0.5 * surflet.obb.size[2] + 0.02));
      label.pose.orientation.w = 1.0;
      label.scale.z = 0.007;
      label.color = hull_color(surflet, 1.0F);
      label.text = snake_case_label(
        "obs_" + std::to_string(surflet.identity.observation_id) + "_cam_" +
        surflet.identity.camera_id);
      markers.markers.push_back(std::move(label));
    }
    return markers;
  }

  MarkerArray cleared_marker_array(const std_msgs::msg::Header & header) const
  {
    MarkerArray markers;
    Marker clear;
    clear.header = header;
    clear.action = Marker::DELETEALL;
    markers.markers.push_back(std::move(clear));
    return markers;
  }

  Marker hypothesis_marker(
    const std_msgs::msg::Header & header, const MultiviewObjectHypothesis & hypothesis,
    const std::string & marker_namespace, int type) const
  {
    Marker marker;
    marker.header = header;
    marker.ns = marker_namespace;
    marker.id = hypothesis_marker_id(hypothesis);
    marker.type = type;
    marker.action = Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.color = hypothesis_color(hypothesis, 0.90F);
    return marker;
  }

  void append_frame_axes(
    const cv::Vec3d & origin, const cv::Matx33d & rotation, double length_m, Marker & marker) const
  {
    const std::array<std_msgs::msg::ColorRGBA, 3> colors{
      color(1.0F, 0.1F, 0.1F, 1.0F), color(0.1F, 1.0F, 0.1F, 1.0F), color(0.1F, 0.4F, 1.0F, 1.0F)};
    for (int axis = 0; axis < 3; ++axis) {
      marker.points.push_back(point(origin));
      marker.points.push_back(point(
        origin + length_m * cv::Vec3d(rotation(0, axis), rotation(1, axis), rotation(2, axis))));
      marker.colors.push_back(colors[static_cast<std::size_t>(axis)]);
      marker.colors.push_back(colors[static_cast<std::size_t>(axis)]);
    }
  }

  geometry_msgs::msg::Pose geometry_pose(
    const cv::Vec3d & position, const cv::Matx33d & rotation) const
  {
    geometry_msgs::msg::Pose pose;
    pose.position = point(position);
    const cv::Vec4d quaternion = rotation_quaternion(rotation);
    pose.orientation.x = quaternion[0];
    pose.orientation.y = quaternion[1];
    pose.orientation.z = quaternion[2];
    pose.orientation.w = quaternion[3];
    return pose;
  }

  geometry_msgs::msg::Pose geometry_pose(const Pose3d & value) const
  {
    geometry_msgs::msg::Pose pose;
    pose.position = point(value.position);
    pose.orientation.x = value.orientation[0];
    pose.orientation.y = value.orientation[1];
    pose.orientation.z = value.orientation[2];
    pose.orientation.w = value.orientation[3];
    return pose;
  }

  geometry_msgs::msg::Vector3 geometry_vector(const cv::Vec3d & value) const
  {
    geometry_msgs::msg::Vector3 output;
    output.x = value[0];
    output.y = value[1];
    output.z = value[2];
    return output;
  }

  semantic_vision_msgs::msg::MultiviewObjectHypothesis hypothesis_message(
    const MultiviewObjectHypothesis & hypothesis,
    const std::vector<BaseFrameSemanticSurflet> & surflets) const
  {
    semantic_vision_msgs::msg::MultiviewObjectHypothesis message;
    message.hypothesis_id = hypothesis.hypothesis_hash;
    std::ostringstream hash_text;
    hash_text << std::hex << std::setfill('0') << std::setw(6)
              << (hypothesis.hypothesis_hash & 0xffffffU);
    message.hypothesis_hash = hash_text.str();
    message.label = hypothesis.hypothesis_label;
    message.result_state = static_cast<std::uint8_t>(hypothesis.state);
    message.class_id = hypothesis.class_id;
    message.class_name = hypothesis.class_name;
    message.accepted_point_count = static_cast<std::uint32_t>(hypothesis.pooled_points.size());
    for (const MultiviewHypothesisContribution & contribution : hypothesis.contributions) {
      message.camera_ids.push_back(contribution.member_identity.camera_id);
      message.camera_point_counts.push_back(static_cast<std::uint32_t>(contribution.point_count));
    }
    for (const MultiviewSurfletIdentity & identity : hypothesis.member_identities) {
      semantic_vision_msgs::msg::MultiviewSurfletRef reference;
      reference.cohort_id = identity.cohort_id;
      reference.camera_id = identity.camera_id;
      reference.observation_id = identity.observation_id;
      reference.source_stamp.sec =
        static_cast<std::int32_t>(identity.source_stamp_ns / 1000000000LL);
      reference.source_stamp.nanosec =
        static_cast<std::uint32_t>(identity.source_stamp_ns % 1000000000LL);
      const auto surflet = std::find_if(
        surflets.begin(), surflets.end(), [&identity](const BaseFrameSemanticSurflet & candidate) {
          return candidate.identity.cohort_id == identity.cohort_id &&
                 candidate.identity.camera_id == identity.camera_id &&
                 candidate.identity.observation_id == identity.observation_id;
        });
      if (surflet != surflets.end()) {
        reference.optical_frame_id = surflet->source_optical_frame_id;
        reference.calibration_sha256 = surflet->calibration_sha256;
        reference.calibration_epoch = surflet->calibration_epoch;
      }
      message.member_surflets.push_back(std::move(reference));
    }
    message.arithmetic_visible_surface_centroid = point(hypothesis.arithmetic_centroid);
    message.visible_surface_geometric_median = point(hypothesis.weighted_geometric_median);
    message.exact_visible_aabb_min = point(hypothesis.exact_aabb.minimum);
    message.exact_visible_aabb_max = point(hypothesis.exact_aabb.maximum);
    message.principal_frame_valid = hypothesis.principal_frame_valid;
    message.visible_surface_principal_frame =
      geometry_pose(hypothesis.arithmetic_centroid, hypothesis.visible_surface_principal_frame);
    message.principal_eigenvalues = geometry_vector(hypothesis.covariance_eigenvalues);
    for (int row = 0; row < 3; ++row) {
      for (int column = 0; column < 3; ++column) {
        message.camera_balanced_covariance[static_cast<std::size_t>(3 * row + column)] =
          hypothesis.camera_balanced_covariance(row, column);
      }
    }
    message.obb_valid = hypothesis.geometry_valid;
    message.visible_surface_obb_pose = geometry_pose(hypothesis.pca_obb.pose);
    message.visible_surface_obb_size = geometry_vector(hypothesis.pca_obb.size);
    message.base_aligned_frame_valid = hypothesis.base_aligned_frame_valid;
    message.base_aligned_object_frame =
      geometry_pose(hypothesis.arithmetic_centroid, hypothesis.base_aligned_object_frame);
    message.canonical_completion_used = hypothesis.canonical_fallback_used;
    message.ambiguous_association = hypothesis.association_ambiguous;
    return message;
  }

  void publish_hypothesis_results(
    const std_msgs::msg::Header & header, const FinalizedMultiviewCohort & cohort,
    std::uint64_t profile_generation, const std::vector<BaseFrameSemanticSurflet> & surflets,
    const std::vector<MultiviewObjectHypothesis> & hypotheses)
  {
    HypothesisArray output;
    output.header = header;
    output.base_frame_id = base_frame_id_;
    output.capture_cohort_id = cohort.cohort_id;
    output.profile_generation = profile_generation;
    output.contributing_camera_count = static_cast<std::uint32_t>(cohort.camera_ids.size());
    output.association_policy_identity = "e03_connected_components_v1_transitive";
    output.characterization_policy_identity = "camera_balanced_visible_surface_v1_voxel_10mm";
    std::set<std::string> calibration_hashes;
    std::set<std::uint64_t> calibration_epochs;
    std::int64_t minimum_stamp_ns = std::numeric_limits<std::int64_t>::max();
    std::int64_t maximum_stamp_ns = std::numeric_limits<std::int64_t>::min();
    for (const BaseFrameSemanticSurflet & surflet : surflets) {
      calibration_hashes.insert(surflet.calibration_sha256);
      calibration_epochs.insert(surflet.calibration_epoch);
      minimum_stamp_ns = std::min(minimum_stamp_ns, surflet.identity.source_stamp_ns);
      maximum_stamp_ns = std::max(maximum_stamp_ns, surflet.identity.source_stamp_ns);
    }
    output.calibration_sha256s.assign(calibration_hashes.begin(), calibration_hashes.end());
    output.calibration_epochs.assign(calibration_epochs.begin(), calibration_epochs.end());
    if (!surflets.empty()) {
      output.source_stamp_span_ms =
        static_cast<float>(maximum_stamp_ns - minimum_stamp_ns) * 1.0e-6F;
    }

    output.hypotheses.reserve(hypotheses.size());
    for (const MultiviewObjectHypothesis & hypothesis : hypotheses) {
      output.hypotheses.push_back(hypothesis_message(hypothesis, surflets));
    }
    hypotheses_publisher_->publish(output);
  }

  void publish_unknown_hypotheses(
    const std_msgs::msg::Header & header, const FinalizedMultiviewCohort & cohort,
    std::uint64_t profile_generation, const std::vector<BaseFrameSemanticSurflet> & surflets,
    const std::vector<MultiviewObjectHypothesis> & hypotheses)
  {
    if (!publish_unknown_hypotheses_) {
      return;
    }
    HypothesisArray output;
    output.header = header;
    output.base_frame_id = base_frame_id_;
    output.capture_cohort_id = cohort.cohort_id;
    output.profile_generation = profile_generation;
    output.contributing_camera_count = static_cast<std::uint32_t>(cohort.camera_ids.size());
    output.association_policy_identity = "e03_connected_components_v1_transitive";
    output.characterization_policy_identity = "camera_balanced_visible_surface_v1_voxel_10mm";
    std::set<std::string> calibration_hashes;
    std::set<std::uint64_t> calibration_epochs;
    std::int64_t minimum_stamp_ns = std::numeric_limits<std::int64_t>::max();
    std::int64_t maximum_stamp_ns = std::numeric_limits<std::int64_t>::min();
    for (const BaseFrameSemanticSurflet & surflet : surflets) {
      calibration_hashes.insert(surflet.calibration_sha256);
      calibration_epochs.insert(surflet.calibration_epoch);
      minimum_stamp_ns = std::min(minimum_stamp_ns, surflet.identity.source_stamp_ns);
      maximum_stamp_ns = std::max(maximum_stamp_ns, surflet.identity.source_stamp_ns);
    }
    output.calibration_sha256s.assign(calibration_hashes.begin(), calibration_hashes.end());
    output.calibration_epochs.assign(calibration_epochs.begin(), calibration_epochs.end());
    if (!surflets.empty()) {
      output.source_stamp_span_ms =
        static_cast<float>(maximum_stamp_ns - minimum_stamp_ns) * 1.0e-6F;
    }
    for (const MultiviewObjectHypothesis & hypothesis : hypotheses) {
      if (hypothesis.association_ambiguous || hypothesis.identity_unresolved) {
        output.hypotheses.push_back(hypothesis_message(hypothesis, surflets));
      }
    }
    unknown_hypotheses_publisher_->publish(output);
  }

  void publish_track_results(
    const std_msgs::msg::Header & header, std::uint64_t profile_generation,
    const std::vector<BaseFrameSemanticSurflet> & surflets,
    const MultiviewObjectTrackerUpdate & tracker_update, std::size_t unknown_count,
    std::int64_t update_time_ns)
  {
    TrackArray output;
    output.header = header;
    output.base_frame_id = base_frame_id_;
    output.tracking_epoch = tracker_update.tracking_epoch;
    output.profile_generation = profile_generation;
    output.tracks_reset = tracker_update.reset_occurred;
    output.unknown_present = unknown_count != 0U;
    output.unknown_count = static_cast<std::uint32_t>(unknown_count);
    output.expired_track_ids = tracker_update.expired_track_ids;
    output.tracks.reserve(tracker_update.tracks.size());
    for (const MultiviewObjectTrack & track : tracker_update.tracks) {
      semantic_vision_msgs::msg::MultiviewObjectTrack message;
      message.track_id = track.track_id;
      message.tracking_epoch = track.tracking_epoch;
      message.object_name = track.object_name;
      message.track_state = static_cast<std::uint8_t>(track.state);
      message.observed_now = track.observed_now;
      message.grasp_ready = track.grasp_ready;
      message.first_seen.sec = static_cast<std::int32_t>(track.first_seen_ns / 1000000000LL);
      message.first_seen.nanosec = static_cast<std::uint32_t>(track.first_seen_ns % 1000000000LL);
      message.last_seen.sec = static_cast<std::int32_t>(track.last_seen_ns / 1000000000LL);
      message.last_seen.nanosec = static_cast<std::uint32_t>(track.last_seen_ns % 1000000000LL);
      const std::int64_t age_ns = std::max<std::int64_t>(0, update_time_ns - track.first_seen_ns);
      const std::int64_t since_seen_ns =
        std::max<std::int64_t>(0, update_time_ns - track.last_seen_ns);
      message.age.sec = static_cast<std::int32_t>(age_ns / 1000000000LL);
      message.age.nanosec = static_cast<std::uint32_t>(age_ns % 1000000000LL);
      message.time_since_seen.sec = static_cast<std::int32_t>(since_seen_ns / 1000000000LL);
      message.time_since_seen.nanosec = static_cast<std::uint32_t>(since_seen_ns % 1000000000LL);
      message.observation_count = track.observation_count;
      message.consecutive_observations = track.consecutive_observations;
      message.missed_update_count = track.missed_update_count;
      message.last_match_distance_m = static_cast<float>(track.last_match_distance_m);
      message.position_jitter_m = static_cast<float>(track.position_jitter_m);
      message.temporal_consistency = static_cast<float>(track.temporal_consistency);
      message.color_name = track.color_name;
      message.representative_color = color(
        static_cast<float>(track.representative_rgb[0]) / 255.0F,
        static_cast<float>(track.representative_rgb[1]) / 255.0F,
        static_cast<float>(track.representative_rgb[2]) / 255.0F, 1.0F);
      message.color_confidence = track.color_confidence;
      message.latest_hypothesis = hypothesis_message(track.latest_hypothesis, surflets);
      message.voxel_size_m = 0.01F;
      std::vector<VoxelPointInput> inputs;
      inputs.reserve(track.latest_hypothesis.pooled_points.size());
      for (const MultiviewHypothesisPoint & hypothesis_point :
           track.latest_hypothesis.pooled_points) {
        VoxelPointInput input;
        input.position = hypothesis_point.sample.position;
        input.camera_id = hypothesis_point.member_identity.camera_id;
        input.member_index = hypothesis_point.member_index;
        inputs.push_back(std::move(input));
      }
      std::vector<OccupiedVoxel3d> voxels;
      const Status voxel_status = build_point_voxel_grid(inputs, voxels);
      if (voxel_status.is_ok()) {
        message.occupied_voxel_centers.reserve(voxels.size());
        for (const OccupiedVoxel3d & voxel : voxels) {
          message.occupied_voxel_centers.push_back(point(voxel.center));
        }
      }
      output.tracks.push_back(std::move(message));
    }
    tracks_publisher_->publish(output);
  }

  void publish_track_markers(
    const std_msgs::msg::Header & header, const MultiviewObjectTrackerUpdate & tracker_update)
  {
    if (!publish_debug_topics_) {
      return;
    }
    const bool labels_enabled = track_marker_publishers_.labels->get_subscription_count() != 0U;
    const bool obbs_enabled = track_marker_publishers_.obbs->get_subscription_count() != 0U;
    const bool frames_enabled =
      track_marker_publishers_.base_frames->get_subscription_count() != 0U;
    const bool surfaces_enabled =
      track_marker_publishers_.voxel_surfaces->get_subscription_count() != 0U;
    const bool wires_enabled =
      track_marker_publishers_.voxel_wireframes->get_subscription_count() != 0U;
    const bool lifecycle_enabled =
      track_marker_publishers_.lifecycle->get_subscription_count() != 0U;
    MarkerArray labels = cleared_marker_array(header);
    MarkerArray obbs = cleared_marker_array(header);
    MarkerArray frames = cleared_marker_array(header);
    MarkerArray surfaces = cleared_marker_array(header);
    MarkerArray wires = cleared_marker_array(header);
    MarkerArray lifecycle = cleared_marker_array(header);
    for (const MultiviewObjectTrack & track : tracker_update.tracks) {
      const MultiviewObjectHypothesis & hypothesis = track.latest_hypothesis;
      const std::int32_t marker_id = static_cast<std::int32_t>(track.track_id & 0x7fffffffU);
      std_msgs::msg::ColorRGBA state_color;
      std::string state_name;
      if (track.state == MultiviewObjectTrackState::TENTATIVE) {
        state_color = color(1.0F, 0.75F, 0.10F, 0.85F);
        state_name = "TENTATIVE";
      } else if (track.state == MultiviewObjectTrackState::COASTING) {
        state_color = color(0.55F, 0.58F, 0.62F, 0.45F);
        state_name = "COASTING";
      } else {
        state_color = color(0.15F, 0.95F, 0.35F, 0.90F);
        state_name = "CONFIRMED";
      }
      auto track_marker = [&](const std::string & marker_namespace, std::int32_t type) {
        Marker marker = hypothesis_marker(header, hypothesis, marker_namespace, type);
        marker.id = marker_id;
        marker.color = state_color;
        return marker;
      };
      if (labels_enabled) {
        Marker marker = track_marker("track_labels", Marker::TEXT_VIEW_FACING);
        marker.pose.position = point(hypothesis.arithmetic_centroid + cv::Vec3d(0.0, 0.0, 0.055));
        marker.scale.z = 0.012;
        const std::string name = track.object_name.empty()
                                   ? "candidate_" + std::to_string(track.track_id)
                                   : track.object_name;
        std::ostringstream text;
        text << name << " " << track.color_name << " " << state_name
             << " consistency=" << std::fixed << std::setprecision(2) << track.temporal_consistency;
        marker.text = snake_case_label(text.str());
        labels.markers.push_back(std::move(marker));
      }
      if (obbs_enabled && hypothesis.geometry_valid) {
        Marker marker = track_marker("track_obbs", Marker::LINE_LIST);
        marker.scale.x = 0.0012;
        append_box_lines(oriented_box_corners(hypothesis.pca_obb), marker);
        obbs.markers.push_back(std::move(marker));
      }
      if (frames_enabled && hypothesis.base_aligned_frame_valid) {
        Marker marker = track_marker("track_base_frames", Marker::LINE_LIST);
        marker.scale.x = 0.003;
        append_frame_axes(
          hypothesis.arithmetic_centroid, hypothesis.base_aligned_object_frame, 0.10, marker);
        frames.markers.push_back(std::move(marker));
      }
      if (lifecycle_enabled) {
        Marker marker = track_marker("track_lifecycle", Marker::SPHERE);
        marker.pose.position = point(hypothesis.arithmetic_centroid);
        marker.scale.x = 0.025;
        marker.scale.y = 0.025;
        marker.scale.z = 0.025;
        lifecycle.markers.push_back(std::move(marker));
      }
      if (surfaces_enabled || wires_enabled) {
        std::vector<VoxelPointInput> inputs;
        inputs.reserve(hypothesis.pooled_points.size());
        for (const MultiviewHypothesisPoint & source : hypothesis.pooled_points) {
          VoxelPointInput input;
          input.position = source.sample.position;
          input.camera_id = source.member_identity.camera_id;
          input.member_index = source.member_index;
          inputs.push_back(std::move(input));
        }
        std::vector<OccupiedVoxel3d> occupied;
        if (build_point_voxel_grid(inputs, occupied).is_ok()) {
          if (surfaces_enabled) {
            Marker marker = track_marker("track_voxel_surfaces", Marker::CUBE_LIST);
            marker.scale.x = 0.01;
            marker.scale.y = 0.01;
            marker.scale.z = 0.01;
            marker.color.a = track.state == MultiviewObjectTrackState::COASTING ? 0.12F : 0.25F;
            for (const OccupiedVoxel3d & voxel : occupied) {
              marker.points.push_back(point(voxel.center));
            }
            surfaces.markers.push_back(std::move(marker));
          }
          if (wires_enabled) {
            Marker marker = track_marker("track_voxel_wireframes", Marker::LINE_LIST);
            marker.scale.x = 0.00025;
            marker.color.a = track.state == MultiviewObjectTrackState::COASTING ? 0.12F : 0.25F;
            for (const OccupiedVoxel3d & voxel : occupied) {
              AxisAlignedBox3d box;
              const cv::Vec3d half(0.005, 0.005, 0.005);
              box.minimum = voxel.center - half;
              box.maximum = voxel.center + half;
              append_box_lines(axis_aligned_box_corners(box), marker);
            }
            wires.markers.push_back(std::move(marker));
          }
        }
      }
    }
    if (labels_enabled) track_marker_publishers_.labels->publish(labels);
    if (obbs_enabled) track_marker_publishers_.obbs->publish(obbs);
    if (frames_enabled) track_marker_publishers_.base_frames->publish(frames);
    if (surfaces_enabled) {
      track_marker_publishers_.voxel_surfaces->publish(surfaces);
    }
    if (wires_enabled) {
      track_marker_publishers_.voxel_wireframes->publish(wires);
    }
    if (lifecycle_enabled) {
      track_marker_publishers_.lifecycle->publish(lifecycle);
    }
  }

  void publish_hypothesis_marker_category(
    const std_msgs::msg::Header & header, const std::vector<BaseFrameSemanticSurflet> & surflets,
    const std::vector<MultiviewObjectHypothesis> & hypotheses, bool publish_unknown,
    const HypothesisMarkerPublishers & publishers)
  {
    const bool labels_enabled = publishers.labels->get_subscription_count() != 0U;
    const bool links_enabled = publishers.member_links->get_subscription_count() != 0U;
    const bool points_enabled = publishers.pooled_points->get_subscription_count() != 0U;
    const bool centroids_enabled = publishers.centroids->get_subscription_count() != 0U;
    const bool medians_enabled = publishers.medians->get_subscription_count() != 0U;
    const bool pca_frames_enabled = publishers.pca_frames->get_subscription_count() != 0U;
    const bool base_frames_enabled = publishers.base_frames->get_subscription_count() != 0U;
    const bool aabbs_enabled = publishers.aabbs->get_subscription_count() != 0U;
    const bool obbs_enabled = publishers.obbs->get_subscription_count() != 0U;
    const bool hulls_enabled = publishers.hulls->get_subscription_count() != 0U;
    const bool ambiguity_enabled = publishers.ambiguity->get_subscription_count() != 0U;
    const bool voxel_surfaces_enabled = publishers.voxel_surfaces->get_subscription_count() != 0U;
    const bool voxel_wires_enabled = publishers.voxel_wireframes->get_subscription_count() != 0U;

    MarkerArray labels = cleared_marker_array(header);
    MarkerArray links = cleared_marker_array(header);
    MarkerArray points = cleared_marker_array(header);
    MarkerArray centroids = cleared_marker_array(header);
    MarkerArray medians = cleared_marker_array(header);
    MarkerArray pca_frames = cleared_marker_array(header);
    MarkerArray base_frames = cleared_marker_array(header);
    MarkerArray aabbs = cleared_marker_array(header);
    MarkerArray obbs = cleared_marker_array(header);
    MarkerArray hulls = cleared_marker_array(header);
    MarkerArray ambiguity = cleared_marker_array(header);
    MarkerArray voxel_surfaces = cleared_marker_array(header);
    MarkerArray voxel_wires = cleared_marker_array(header);

    for (const MultiviewObjectHypothesis & hypothesis : hypotheses) {
      const bool is_unknown = hypothesis.association_ambiguous || hypothesis.identity_unresolved;
      if (is_unknown != publish_unknown) {
        continue;
      }
      if (labels_enabled) {
        Marker marker =
          hypothesis_marker(header, hypothesis, "hypothesis_labels", Marker::TEXT_VIEW_FACING);
        marker.pose.position = point(hypothesis.arithmetic_centroid + cv::Vec3d(0.0, 0.0, 0.035));
        marker.scale.z = 0.009;
        marker.text = snake_case_label(hypothesis.hypothesis_label);
        labels.markers.push_back(std::move(marker));
      }
      if (links_enabled) {
        Marker marker =
          hypothesis_marker(header, hypothesis, "hypothesis_member_links", Marker::LINE_LIST);
        marker.scale.x = 0.001;
        for (const std::size_t member_index : hypothesis.member_indices) {
          marker.points.push_back(point(hypothesis.arithmetic_centroid));
          marker.points.push_back(point(surflets[member_index].arithmetic_centroid));
        }
        links.markers.push_back(std::move(marker));
      }
      if (points_enabled) {
        Marker marker =
          hypothesis_marker(header, hypothesis, "hypothesis_pooled_points", Marker::POINTS);
        marker.scale.x = 0.0025;
        marker.scale.y = 0.0025;
        for (const MultiviewHypothesisPoint & pooled : hypothesis.pooled_points) {
          marker.points.push_back(point(pooled.sample.position));
        }
        points.markers.push_back(std::move(marker));
      }
      if (centroids_enabled) {
        Marker marker =
          hypothesis_marker(header, hypothesis, "hypothesis_centroids", Marker::SPHERE);
        marker.pose.position = point(hypothesis.arithmetic_centroid);
        marker.scale.x = 0.018;
        marker.scale.y = 0.018;
        marker.scale.z = 0.018;
        centroids.markers.push_back(std::move(marker));
      }
      if (medians_enabled) {
        Marker marker = hypothesis_marker(header, hypothesis, "hypothesis_medians", Marker::CUBE);
        marker.pose.position = point(hypothesis.weighted_geometric_median);
        marker.scale.x = 0.014;
        marker.scale.y = 0.014;
        marker.scale.z = 0.014;
        medians.markers.push_back(std::move(marker));
      }
      if (pca_frames_enabled && hypothesis.principal_frame_valid) {
        Marker marker =
          hypothesis_marker(header, hypothesis, "hypothesis_pca_frames", Marker::LINE_LIST);
        marker.scale.x = 0.002;
        append_frame_axes(
          hypothesis.arithmetic_centroid, hypothesis.visible_surface_principal_frame, 0.08, marker);
        pca_frames.markers.push_back(std::move(marker));
      }
      if (base_frames_enabled && hypothesis.base_aligned_frame_valid) {
        Marker marker = hypothesis_marker(
          header, hypothesis, "hypothesis_base_aligned_frames", Marker::LINE_LIST);
        marker.scale.x = 0.003;
        append_frame_axes(
          hypothesis.arithmetic_centroid, hypothesis.base_aligned_object_frame, 0.10, marker);
        base_frames.markers.push_back(std::move(marker));
      }
      if (aabbs_enabled) {
        Marker marker =
          hypothesis_marker(header, hypothesis, "hypothesis_aabbs", Marker::LINE_LIST);
        marker.scale.x = 0.0005;
        append_box_lines(axis_aligned_box_corners(hypothesis.exact_aabb), marker);
        aabbs.markers.push_back(std::move(marker));
      }
      if (obbs_enabled && hypothesis.geometry_valid) {
        Marker marker = hypothesis_marker(header, hypothesis, "hypothesis_obbs", Marker::LINE_LIST);
        marker.scale.x = 0.0008;
        append_box_lines(oriented_box_corners(hypothesis.pca_obb), marker);
        obbs.markers.push_back(std::move(marker));
      }
      if (ambiguity_enabled && hypothesis.association_ambiguous) {
        Marker marker =
          hypothesis_marker(header, hypothesis, "hypothesis_ambiguity", Marker::SPHERE);
        marker.pose.position = point(hypothesis.arithmetic_centroid);
        marker.scale.x = 0.035;
        marker.scale.y = 0.035;
        marker.scale.z = 0.035;
        marker.color = color(1.0F, 0.1F, 0.1F, 0.35F);
        ambiguity.markers.push_back(std::move(marker));
      }
      if (hulls_enabled && hypothesis.pooled_points.size() >= 4U) {
        BaseFrameSemanticSurflet pooled;
        pooled.accepted_points.reserve(hypothesis.pooled_points.size());
        for (const MultiviewHypothesisPoint & source : hypothesis.pooled_points) {
          pooled.accepted_points.push_back(source.sample);
        }
        std::vector<ConvexHullTriangle3d> triangles;
        if (build_convex_hull_3d(pooled, triangles).is_ok()) {
          Marker marker =
            hypothesis_marker(header, hypothesis, "hypothesis_convex_hulls", Marker::TRIANGLE_LIST);
          marker.scale.x = 1.0;
          marker.scale.y = 1.0;
          marker.scale.z = 1.0;
          marker.color = hypothesis_color(hypothesis, 0.25F);
          for (const ConvexHullTriangle3d & triangle : triangles) {
            marker.points.push_back(point(triangle[0]));
            marker.points.push_back(point(triangle[1]));
            marker.points.push_back(point(triangle[2]));
          }
          hulls.markers.push_back(std::move(marker));
        }
      }
      if (voxel_surfaces_enabled || voxel_wires_enabled) {
        std::vector<VoxelPointInput> voxel_inputs;
        voxel_inputs.reserve(hypothesis.pooled_points.size());
        for (const MultiviewHypothesisPoint & source : hypothesis.pooled_points) {
          VoxelPointInput input;
          input.position = source.sample.position;
          input.camera_id = source.member_identity.camera_id;
          input.member_index = source.member_index;
          voxel_inputs.push_back(std::move(input));
        }
        std::vector<OccupiedVoxel3d> occupied;
        if (build_point_voxel_grid(voxel_inputs, 0.01, occupied).is_ok()) {
          if (voxel_surfaces_enabled) {
            Marker marker =
              hypothesis_marker(header, hypothesis, "hypothesis_voxel_surfaces", Marker::CUBE_LIST);
            marker.scale.x = 0.01;
            marker.scale.y = 0.01;
            marker.scale.z = 0.01;
            marker.color = color(1.0F, 1.0F, 1.0F, 0.25F);
            for (const OccupiedVoxel3d & voxel : occupied) {
              marker.points.push_back(point(voxel.center));
            }
            voxel_surfaces.markers.push_back(std::move(marker));
          }
          if (voxel_wires_enabled) {
            Marker marker = hypothesis_marker(
              header, hypothesis, "hypothesis_voxel_wireframes", Marker::LINE_LIST);
            marker.scale.x = 0.00025;
            marker.color = color(1.0F, 1.0F, 1.0F, 0.25F);
            for (const OccupiedVoxel3d & voxel : occupied) {
              const cv::Vec3d half(0.005, 0.005, 0.005);
              AxisAlignedBox3d box;
              box.minimum = voxel.center - half;
              box.maximum = voxel.center + half;
              append_box_lines(axis_aligned_box_corners(box), marker);
            }
            voxel_wires.markers.push_back(std::move(marker));
          }
        }
      }
    }

    if (labels_enabled) publishers.labels->publish(labels);
    if (links_enabled) publishers.member_links->publish(links);
    if (points_enabled) publishers.pooled_points->publish(points);
    if (centroids_enabled) publishers.centroids->publish(centroids);
    if (medians_enabled) publishers.medians->publish(medians);
    if (pca_frames_enabled) {
      publishers.pca_frames->publish(pca_frames);
    }
    if (base_frames_enabled) {
      publishers.base_frames->publish(base_frames);
    }
    if (aabbs_enabled) publishers.aabbs->publish(aabbs);
    if (obbs_enabled) publishers.obbs->publish(obbs);
    if (hulls_enabled) publishers.hulls->publish(hulls);
    if (ambiguity_enabled) {
      publishers.ambiguity->publish(ambiguity);
    }
    if (voxel_surfaces_enabled) {
      publishers.voxel_surfaces->publish(voxel_surfaces);
    }
    if (voxel_wires_enabled) {
      publishers.voxel_wireframes->publish(voxel_wires);
    }
  }

  void publish_hypothesis_markers(
    const std_msgs::msg::Header & header, const std::vector<BaseFrameSemanticSurflet> & surflets,
    const std::vector<MultiviewObjectHypothesis> & hypotheses)
  {
    if (!publish_debug_topics_) {
      return;
    }
    publish_hypothesis_marker_category(
      header, surflets, hypotheses, false, known_hypothesis_publishers_);
    publish_hypothesis_marker_category(
      header, surflets, hypotheses, true, unknown_hypothesis_publishers_);
  }

  void publish_markers(
    const MarkerPublisher::SharedPtr & publisher, MarkerArray markers,
    MultiviewMarkerRetention & retention)
  {
    if (!publish_debug_topics_) {
      return;
    }
    if (publisher->get_subscription_count() == 0U) {
      return;
    }
    std::set<MultiviewMarkerIdentity> current;
    for (const Marker & marker : markers.markers) {
      current.insert(MultiviewMarkerIdentity{marker.ns, marker.id});
    }
    std::vector<MultiviewMarkerIdentity> expired;
    if (rendering_updated_camera_id_.empty()) {
      for (const std::string & camera_id : camera_ids_) {
        const std::vector<MultiviewMarkerIdentity> camera_expired =
          retention.update(current, camera_id, false);
        expired.insert(expired.end(), camera_expired.begin(), camera_expired.end());
      }
    } else {
      expired =
        retention.update(current, rendering_updated_camera_id_, rendering_force_expire_camera_);
    }
    for (const MultiviewMarkerIdentity & identity : expired) {
      Marker deletion;
      deletion.header = marker_header();
      deletion.ns = identity.marker_namespace;
      deletion.id = identity.marker_id;
      deletion.action = Marker::DELETE;
      markers.markers.push_back(std::move(deletion));
    }
    publisher->publish(markers);
  }

  void publish_status(
    const FinalizedMultiviewCohort & cohort, std::size_t surflet_count, std::size_t point_count,
    std::size_t error_count, std::size_t e00_edge_count, std::size_t e01_edge_count,
    std::size_t e02_edge_count, std::size_t e03_edge_count, std::size_t hypothesis_count)
  {
    if (!publish_debug_topics_) {
      return;
    }
    if (status_publisher_->get_subscription_count() == 0U) {
      return;
    }
    Marker marker;
    marker.header = marker_header();
    marker.ns = "l01_status";
    marker.id = 0;
    marker.type = Marker::TEXT_VIEW_FACING;
    marker.action = Marker::ADD;
    marker.pose.position.x = 0.0;
    marker.pose.position.y = 0.0;
    marker.pose.position.z = 1.25;
    marker.pose.orientation.w = 1.0;
    marker.scale.z = 0.045;
    marker.color =
      error_count == 0U ? color(0.35F, 1.0F, 0.55F, 1.0F) : color(1.0F, 0.45F, 0.15F, 1.0F);
    std::ostringstream text;
    text << "W01 L01 BASE_GEOMETRY | cohort " << cohort.cohort_id << " | "
         << multiview_cohort_state_name(cohort.state) << " | cameras " << cohort.camera_ids.size()
         << "/" << camera_ids_.size() << " | surflets " << surflet_count << " | points "
         << point_count << " | errors " << error_count << " | edges E00 " << e00_edge_count
         << " E01 " << e01_edge_count << " E02 " << e02_edge_count << " E03 " << e03_edge_count
         << " | hypotheses " << hypothesis_count << " | stable atomic " << stability_ms_ << " ms";
    if (!cohort.missing_camera_ids.empty()) {
      text << " | missing ";
      for (std::size_t index = 0; index < cohort.missing_camera_ids.size(); ++index) {
        if (index != 0U) {
          text << ",";
        }
        text << cohort.missing_camera_ids[index];
      }
    }
    marker.text = snake_case_label(text.str());
    MarkerArray markers;
    markers.markers.push_back(std::move(marker));
    status_publisher_->publish(markers);
  }

  void process_cohort(const FinalizedMultiviewCohort & cohort, bool force_render = false)
  {
    auto found = pending_messages_.find(cohort.cohort_id);
    if (found == pending_messages_.end()) {
      return;
    }
    std::map<std::string, SurfletArray::ConstSharedPtr> messages = std::move(found->second);
    pending_messages_.erase(found);
    if (!force_render) {
      return;
    }
    std::set<std::uint64_t> profile_generations;
    for (const auto & entry : messages) {
      profile_generations.insert(entry.second->profile_generation);
    }
    if (profile_generations.size() > 1U) {
      RCLCPP_WARN(
        get_logger(), "Cohort %lu rejected: mixed profile generations",
        static_cast<unsigned long>(cohort.cohort_id));
      return;
    }
    const std::int64_t current_time_ms = steady_time_ms();

    std::vector<BaseFrameSemanticSurflet> transformed;
    std::size_t errors = 0U;
    for (const auto & entry : messages) {
      const SurfletArray & array = *entry.second;
      geometry_msgs::msg::TransformStamped transform_message;
      try {
        transform_message = tf_buffer_->lookupTransform(
          base_frame_id_, array.optical_frame_id, rclcpp::Time(array.header.stamp),
          std::chrono::milliseconds(100));
      } catch (const std::exception & exception) {
        ++errors;
        RCLCPP_WARN(
          get_logger(), "Cohort %lu camera %s TF unavailable: %s",
          static_cast<unsigned long>(cohort.cohort_id), entry.first.c_str(), exception.what());
        continue;
      }
      RigidTransform3d transform;
      try {
        transform = rigid_transform(transform_message);
      } catch (const std::exception & exception) {
        ++errors;
        RCLCPP_WARN(get_logger(), "%s", exception.what());
        continue;
      }
      for (const auto & surflet : array.surflets) {
        SourceFrameSemanticSurflet source;
        std::string error;
        if (!reconstruct_source(array, surflet, source, error)) {
          ++errors;
          continue;
        }
        BaseFrameSemanticSurflet base;
        const Status status =
          transform_base_frame_semantic_surflet(source, transform, base_frame_id_, base);
        if (!status.is_ok()) {
          ++errors;
          continue;
        }
        transformed.push_back(std::move(base));
      }
    }

    const std_msgs::msg::Header header = cohort_output_header(messages);
    MarkerArray points;
    MarkerArray aabbs;
    MarkerArray obbs;
    MarkerArray centroids;
    MarkerArray medians;
    MarkerArray frames;
    std::size_t point_count = 0U;
    for (const BaseFrameSemanticSurflet & surflet : transformed) {
      point_count += surflet.accepted_points.size();
      if (publish_debug_topics_ && points_publisher_->get_subscription_count() != 0U) {
        points.markers.push_back(points_marker(header, surflet));
      }
      if (publish_debug_topics_ && aabbs_publisher_->get_subscription_count() != 0U) {
        aabbs.markers.push_back(aabb_marker(header, surflet));
      }
      if (publish_debug_topics_ && obbs_publisher_->get_subscription_count() != 0U) {
        obbs.markers.push_back(obb_marker(header, surflet));
      }
      if (publish_debug_topics_ && centroids_publisher_->get_subscription_count() != 0U) {
        centroids.markers.push_back(center_marker(header, surflet, false));
      }
      if (publish_debug_topics_ && medians_publisher_->get_subscription_count() != 0U) {
        medians.markers.push_back(center_marker(header, surflet, true));
      }
      if (publish_debug_topics_ && frames_publisher_->get_subscription_count() != 0U) {
        frames.markers.push_back(frame_marker(header, surflet));
      }
    }
    std::vector<MultiviewSemanticCandidateEdge> semantic_candidate_edges =
      build_multiview_semantic_candidate_edges(transformed);
    const std::map<std::size_t, std::vector<ConvexHullTriangle3d>> convex_hulls =
      build_e02_convex_hulls(transformed, semantic_candidate_edges);
    promote_e03_convex_hull_contacts(semantic_candidate_edges, convex_hulls);
    std::vector<MultiviewE03CliqueCandidate> clique_candidates;
    const Status clique_status = extract_multiview_e03_clique_candidates(
      transformed, semantic_candidate_edges, clique_candidates);
    std::vector<MultiviewObjectHypothesis> object_hypotheses;
    if (!clique_status.is_ok()) {
      ++errors;
      RCLCPP_WARN(
        get_logger(), "Cohort %lu hypothesis extraction failed: %s",
        static_cast<unsigned long>(cohort.cohort_id), clique_status.message().c_str());
    } else {
      object_hypotheses.reserve(clique_candidates.size());
      for (const MultiviewE03CliqueCandidate & candidate : clique_candidates) {
        MultiviewObjectHypothesis hypothesis;
        const Status hypothesis_status = build_multiview_object_hypothesis(
          transformed, candidate.member_indices, candidate.identity_hash, candidate.label,
          candidate.ambiguous, candidate.singleton_unresolved, hypothesis);
        if (!hypothesis_status.is_ok()) {
          ++errors;
          continue;
        }
        object_hypotheses.push_back(std::move(hypothesis));
      }
    }
    const std::size_t unknown_hypothesis_count = static_cast<std::size_t>(std::count_if(
      object_hypotheses.begin(), object_hypotheses.end(),
      [](const MultiviewObjectHypothesis & hypothesis) {
        return hypothesis.association_ambiguous || hypothesis.identity_unresolved;
      }));
    const std::int64_t tracker_update_time_ns = now().nanoseconds();
    MultiviewObjectTrackerUpdate tracker_update;
    const Status tracker_status =
      object_tracker_->update(tracker_update_time_ns, object_hypotheses, tracker_update);
    if (!tracker_status.is_ok()) {
      ++errors;
      RCLCPP_WARN(
        get_logger(), "Object tracking update failed: %s", tracker_status.message().c_str());
    }
    std::array<MarkerArray, 4> edge_markers;
    if (publish_debug_topics_) {
      edge_markers = edge_level_markers(header, transformed, semantic_candidate_edges);
    }
    const std::size_t e00_edge_count = static_cast<std::size_t>(std::count_if(
      semantic_candidate_edges.begin(), semantic_candidate_edges.end(),
      [](const MultiviewSemanticCandidateEdge & edge) {
        return edge.level == MultiviewEdgeLevel::kE00RemoteCandidate;
      }));
    const std::size_t e01_edge_count = static_cast<std::size_t>(std::count_if(
      semantic_candidate_edges.begin(), semantic_candidate_edges.end(),
      [](const MultiviewSemanticCandidateEdge & edge) {
        return edge.level == MultiviewEdgeLevel::kE01ExtentNearCandidate;
      }));
    const std::size_t e02_edge_count = static_cast<std::size_t>(std::count_if(
      semantic_candidate_edges.begin(), semantic_candidate_edges.end(),
      [](const MultiviewSemanticCandidateEdge & edge) {
        return edge.level == MultiviewEdgeLevel::kE02ObbContact;
      }));
    const std::size_t e03_edge_count = static_cast<std::size_t>(std::count_if(
      semantic_candidate_edges.begin(), semantic_candidate_edges.end(),
      [](const MultiviewSemanticCandidateEdge & edge) {
        return edge.level == MultiviewEdgeLevel::kE03ConvexHullContact;
      }));
    if (publish_debug_topics_) {
      publish_markers(points_publisher_, std::move(points), point_retention_);
      publish_markers(aabbs_publisher_, std::move(aabbs), aabb_retention_);
      publish_markers(obbs_publisher_, std::move(obbs), obb_retention_);
      publish_markers(centroids_publisher_, std::move(centroids), centroid_retention_);
      publish_markers(medians_publisher_, std::move(medians), median_retention_);
      publish_markers(frames_publisher_, std::move(frames), frame_retention_);
      e00_remote_edges_publisher_->publish(edge_markers[0]);
      e01_extent_near_edges_publisher_->publish(edge_markers[1]);
      e02_obb_contact_edges_publisher_->publish(edge_markers[2]);
      e03_convex_hull_contact_edges_publisher_->publish(edge_markers[3]);
      if (e03_convex_hulls_publisher_->get_subscription_count() != 0U) {
        e03_convex_hulls_publisher_->publish(
          e02_convex_hull_markers(header, transformed, convex_hulls));
      }
    }
    publish_hypothesis_results(
      header, cohort, messages.begin()->second->profile_generation, transformed, object_hypotheses);
    if (publish_unknown_hypotheses_) {
      publish_unknown_hypotheses(
        header, cohort, messages.begin()->second->profile_generation, transformed,
        object_hypotheses);
    }
    if (tracker_status.is_ok()) {
      publish_track_results(
        header, messages.begin()->second->profile_generation, transformed, tracker_update,
        unknown_hypothesis_count, tracker_update_time_ns);
      publish_track_markers(header, tracker_update);
    }
    publish_hypothesis_markers(header, transformed, object_hypotheses);
    publish_status(
      cohort, transformed.size(), point_count, errors, e00_edge_count, e01_edge_count,
      e02_edge_count, e03_edge_count, object_hypotheses.size());
    last_stable_render_ms_ = current_time_ms;
    RCLCPP_INFO(
      get_logger(),
      "Graph cohort=%lu state=%s cameras=%zu surflets=%zu points=%zu "
      "errors=%zu E00=%zu E01=%zu E02=%zu E03=%zu hypotheses=%zu "
      "tracks=%zu unknown=%zu",
      static_cast<unsigned long>(cohort.cohort_id), multiview_cohort_state_name(cohort.state),
      cohort.camera_ids.size(), transformed.size(), point_count, errors, e00_edge_count,
      e01_edge_count, e02_edge_count, e03_edge_count, object_hypotheses.size(),
      tracker_update.tracks.size(), unknown_hypothesis_count);
  }

  std::string base_frame_id_;
  std::vector<std::string> camera_ids_;
  std::vector<std::string> surflet_topics_;
  bool publish_debug_topics_ = false;
  bool publish_unknown_hypotheses_ = false;
  std::unique_ptr<MultiviewCohortAssembler> assembler_;
  std::unique_ptr<MultiviewObjectTracker> object_tracker_;
  std::map<std::uint64_t, std::map<std::string, SurfletArray::ConstSharedPtr>> pending_messages_;
  std::map<std::string, SurfletArray::ConstSharedPtr> latest_messages_;
  std::string rendering_updated_camera_id_;
  bool rendering_force_expire_camera_ = false;
  std::map<std::string, CameraFreshness> camera_freshness_;
  std::int64_t stability_ms_ = 1000;
  std::int64_t camera_expiry_minimum_ms_ = 5000;
  std::int64_t last_stable_render_ms_ = 0;
  std::int64_t startup_time_ms_ = 0;
  std::uint64_t stable_snapshot_cycle_id_ = 0U;
  bool has_rendered_full_snapshot_ = false;
  std::uint64_t active_profile_generation_ = 0U;
  double aabb_line_width_m_ = 0.0005;
  double obb_line_width_m_ = 0.0008;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::vector<rclcpp::Subscription<SurfletArray>::SharedPtr> subscriptions_;
  rclcpp::TimerBase::SharedPtr timer_;
  MarkerPublisher::SharedPtr points_publisher_;
  MarkerPublisher::SharedPtr aabbs_publisher_;
  MarkerPublisher::SharedPtr obbs_publisher_;
  MarkerPublisher::SharedPtr centroids_publisher_;
  MarkerPublisher::SharedPtr medians_publisher_;
  MarkerPublisher::SharedPtr frames_publisher_;
  MarkerPublisher::SharedPtr status_publisher_;
  MarkerPublisher::SharedPtr e00_remote_edges_publisher_;
  MarkerPublisher::SharedPtr e01_extent_near_edges_publisher_;
  MarkerPublisher::SharedPtr e02_obb_contact_edges_publisher_;
  MarkerPublisher::SharedPtr e03_convex_hull_contact_edges_publisher_;
  MarkerPublisher::SharedPtr e03_convex_hulls_publisher_;
  HypothesisPublisher::SharedPtr hypotheses_publisher_;
  HypothesisPublisher::SharedPtr unknown_hypotheses_publisher_;
  TrackPublisher::SharedPtr tracks_publisher_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_tracks_service_;
  HypothesisMarkerPublishers known_hypothesis_publishers_;
  HypothesisMarkerPublishers unknown_hypothesis_publishers_;
  TrackMarkerPublishers track_marker_publishers_;
  MultiviewMarkerRetention point_retention_;
  MultiviewMarkerRetention aabb_retention_;
  MultiviewMarkerRetention obb_retention_;
  MultiviewMarkerRetention centroid_retention_;
  MultiviewMarkerRetention median_retention_;
  MultiviewMarkerRetention frame_retention_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_handle_;
};

}  // namespace semantic_vision

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<semantic_vision::MultiviewSemanticSurfletFusionNode>());
  } catch (const std::exception & exception) {
    std::cerr << "multiview_semantic_surflet_fusion_node: " << exception.what() << std::endl;
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
