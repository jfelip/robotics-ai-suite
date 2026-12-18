// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cv_bridge/cv_bridge.hpp>
#include <deque>
#include <geometry_msgs/msg/quaternion.hpp>
#include <image_transport/image_transport.hpp>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <semantic_vision_msgs/msg/semantic_surflet.hpp>
#include <semantic_vision_msgs/msg/semantic_surflet_array.hpp>
#include <semantic_vision_msgs/msg/vision_instance_array.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "semantic_vision_core/semantic_surflet_geometry.h"
#include "semantic_vision_core/sha256_calculator.h"
#include "semantic_vision_core/source_pixel_roi.h"
#include "semantic_vision_ros/shm_image_conversions.hpp"

namespace semantic_vision
{
namespace
{

static_assert(
  semantic_vision_msgs::msg::SemanticSurflet::OUTSIDE_DETECTOR_SUPPORT ==
  static_cast<std::uint8_t>(SemanticSurfletSupportState::kOutsideDetectorSupport));
static_assert(
  semantic_vision_msgs::msg::SemanticSurflet::ACCEPTED_MEASURED_DEPTH ==
  static_cast<std::uint8_t>(SemanticSurfletSupportState::kAcceptedMeasuredDepth));
static_assert(
  semantic_vision_msgs::msg::SemanticSurflet::MISSING_DEPTH_UNRESOLVED ==
  static_cast<std::uint8_t>(SemanticSurfletSupportState::kMissingDepthUnresolved));
static_assert(
  semantic_vision_msgs::msg::SemanticSurflet::MEASURED_DEPTH_REJECTED_GRAPH_EROSION ==
  static_cast<std::uint8_t>(SemanticSurfletSupportState::kMeasuredDepthRejectedGraphErosion));
static_assert(
  semantic_vision_msgs::msg::SemanticSurflet::MEASURED_DEPTH_REJECTED_NON_DOMINANT_COMPONENT ==
  static_cast<std::uint8_t>(
    SemanticSurfletSupportState::kMeasuredDepthRejectedNonDominantComponent));
static_assert(
  semantic_vision_msgs::msg::SemanticSurflet::MEASURED_DEPTH_REJECTED_LEGACY_POLICY ==
  static_cast<std::uint8_t>(SemanticSurfletSupportState::kMeasuredDepthRejectedLegacyPolicy));

std::int64_t stamp_ns(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<std::int64_t>(stamp.sec) * 1000000000LL +
         static_cast<std::int64_t>(stamp.nanosec);
}

struct CachedImage
{
  std_msgs::msg::Header header;
  std::int64_t stamp = 0;
  sensor_msgs::msg::Image::ConstSharedPtr message;
};

geometry_msgs::msg::Point point_message(const cv::Vec3d & point)
{
  geometry_msgs::msg::Point output;
  output.x = point[0];
  output.y = point[1];
  output.z = point[2];
  return output;
}

geometry_msgs::msg::Quaternion quaternion_message(const cv::Matx33d & rotation)
{
  geometry_msgs::msg::Quaternion output;
  const double trace = rotation(0, 0) + rotation(1, 1) + rotation(2, 2);
  if (trace > 0.0) {
    const double scale = 2.0 * std::sqrt(trace + 1.0);
    output.w = 0.25 * scale;
    output.x = (rotation(2, 1) - rotation(1, 2)) / scale;
    output.y = (rotation(0, 2) - rotation(2, 0)) / scale;
    output.z = (rotation(1, 0) - rotation(0, 1)) / scale;
  } else if (rotation(0, 0) > rotation(1, 1) && rotation(0, 0) > rotation(2, 2)) {
    const double scale = 2.0 * std::sqrt(1.0 + rotation(0, 0) - rotation(1, 1) - rotation(2, 2));
    output.w = (rotation(2, 1) - rotation(1, 2)) / scale;
    output.x = 0.25 * scale;
    output.y = (rotation(0, 1) + rotation(1, 0)) / scale;
    output.z = (rotation(0, 2) + rotation(2, 0)) / scale;
  } else if (rotation(1, 1) > rotation(2, 2)) {
    const double scale = 2.0 * std::sqrt(1.0 + rotation(1, 1) - rotation(0, 0) - rotation(2, 2));
    output.w = (rotation(0, 2) - rotation(2, 0)) / scale;
    output.x = (rotation(0, 1) + rotation(1, 0)) / scale;
    output.y = 0.25 * scale;
    output.z = (rotation(1, 2) + rotation(2, 1)) / scale;
  } else {
    const double scale = 2.0 * std::sqrt(1.0 + rotation(2, 2) - rotation(0, 0) - rotation(1, 1));
    output.w = (rotation(1, 0) - rotation(0, 1)) / scale;
    output.x = (rotation(0, 2) + rotation(2, 0)) / scale;
    output.y = (rotation(1, 2) + rotation(2, 1)) / scale;
    output.z = 0.25 * scale;
  }
  if (output.w < 0.0) {
    output.x = -output.x;
    output.y = -output.y;
    output.z = -output.z;
    output.w = -output.w;
  }
  return output;
}

sensor_msgs::msg::Image image_message(
  const std_msgs::msg::Header & header, const std::string & encoding, const cv::Mat & image)
{
  if (image.empty()) {
    return sensor_msgs::msg::Image();
  }
  return *cv_bridge::CvImage(header, encoding, image).toImageMsg();
}

std::string calibration_text(const sensor_msgs::msg::CameraInfo & info)
{
  std::ostringstream text;
  text << std::setprecision(17) << info.width << '|' << info.height << '|' << info.header.frame_id
       << '|' << info.distortion_model;
  for (const double value : info.d) {
    text << '|' << value;
  }
  for (const double value : info.k) {
    text << '|' << value;
  }
  for (const double value : info.r) {
    text << '|' << value;
  }
  for (const double value : info.p) {
    text << '|' << value;
  }
  text << '|' << info.binning_x << '|' << info.binning_y << '|' << info.roi.x_offset << '|'
       << info.roi.y_offset << '|' << info.roi.width << '|' << info.roi.height << '|'
       << info.roi.do_rectify;
  return text.str();
}

}  // namespace

class SemanticSurfletNode final : public rclcpp::Node
{
public:
  SemanticSurfletNode()
  : Node("semantic_surflet_node"), geometry_builder_(declare_geometry_config())
  {
    stream_id_ = declare_parameter<std::string>("stream_id", "");
    const std::string rgb_topic = declare_parameter<std::string>("rgb_topic", "");
    // rgb_encoding/rgb_reliable retained for launch compatibility; the SHM and
    // image paths both yield RGB8, and the SHM frame QoS is fixed by the producer.
    declare_parameter<std::string>("rgb_encoding", sensor_msgs::image_encodings::RGB8);
    declare_parameter<bool>("rgb_reliable", false);
    // shm reads the producer's shared-memory rings; image subscribes to
    // sensor_msgs/Image on rgb_topic and depth_topic; compressed subscribes to the
    // compressed transports of those topics and decodes them.
    const std::string image_transport = declare_parameter<std::string>("image_transport", "shm");
    const std::string depth_transport_param =
      declare_parameter<std::string>("depth_image_transport", "");
    const std::string depth_transport =
      depth_transport_param.empty() ? image_transport : depth_transport_param;
    const std::string depth_topic = declare_parameter<std::string>("depth_topic", "");
    const std::string camera_info_topic = declare_parameter<std::string>("camera_info_topic", "");
    const std::string instances_topic = declare_parameter<std::string>("instances_topic", "");
    const std::string output_topic = declare_parameter<std::string>("output_topic", "");
    depth_scale_m_ = declare_parameter<double>("depth_scale_m", 0.001);
    max_depth_skew_ns_ =
      static_cast<std::int64_t>(declare_parameter<double>("max_depth_skew_ms", 50.0) * 1.0e6);
    const int image_cache_frames = declare_parameter<int>("image_cache_frames", 32);
    image_cache_frames_ = static_cast<std::size_t>(image_cache_frames);
    image_border_margin_pixels_ = declare_parameter<int>("image_border_margin_pixels", 3);
    minimum_surface_area_m2_ = declare_parameter<double>("minimum_surface_area_m2", 0.0015);
    if (
      stream_id_.empty() || rgb_topic.empty() || depth_topic.empty() || camera_info_topic.empty() ||
      instances_topic.empty() || output_topic.empty() || !std::isfinite(depth_scale_m_) ||
      depth_scale_m_ <= 0.0 || max_depth_skew_ns_ < 0 || image_cache_frames < 2 ||
      image_cache_frames > 256 || image_border_margin_pixels_ < 0 ||
      image_border_margin_pixels_ > 64 || !std::isfinite(minimum_surface_area_m2_) ||
      minimum_surface_area_m2_ < 0.0 || minimum_surface_area_m2_ > 0.01) {
      throw std::runtime_error(
        "stream_id and RGB-D surflet topics are required; invalid depth parameters");
    }
    if (image_transport != "shm" && image_transport != "image" && image_transport != "compressed") {
      throw std::runtime_error("image_transport must be shm, image or compressed");
    }
    if (depth_transport != "shm" && depth_transport != "image" && depth_transport != "compressed") {
      throw std::runtime_error("depth_image_transport must be shm, image or compressed");
    }
    const Status geometry_status = geometry_config_.validate();
    if (!geometry_status.is_ok()) {
      throw std::runtime_error(geometry_status.message());
    }
    processing_enabled_.store(declare_parameter<bool>("processing_enabled", true));
    parameter_callback_handle_ =
      add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter> & parameters) {
        return update_filter_parameters(parameters);
      });

    const rclcpp::QoS image_qos = rclcpp::SensorDataQoS();
    subscribe_rgb_stream(rgb_topic, image_transport);
    subscribe_depth_stream(depth_topic, depth_transport);
    camera_info_subscription_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      camera_info_topic, image_qos, [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr message) {
        receive_camera_info(*message);
      });
    instances_subscription_ = create_subscription<semantic_vision_msgs::msg::VisionInstanceArray>(
      instances_topic, rclcpp::QoS(2).reliable(),
      [this](semantic_vision_msgs::msg::VisionInstanceArray::ConstSharedPtr message) {
        if (!processing_enabled_.load()) {
          return;
        }
        receive_instances(std::move(message), true);
      });
    publisher_ = create_publisher<semantic_vision_msgs::msg::SemanticSurfletArray>(
      output_topic, rclcpp::QoS(32).reliable().durability_volatile());
  }

private:
  SemanticSurfletGeometryConfig declare_geometry_config()
  {
    SemanticSurfletGeometryConfig config;
    config.continuity.absolute_floor_m =
      static_cast<float>(declare_parameter<double>("continuity_absolute_floor_m", 0.01));
    config.continuity.inverse_depth_jump_m_inv =
      static_cast<float>(declare_parameter<double>("continuity_inverse_depth_jump_m_inv", 0.02));
    config.support_graph.erosion_layers =
      declare_parameter<int>("graph_erosion_layers", semantic_vision::kDefaultGraphErosionLayers);
    config.support_graph.maximum_depth_jump_m =
      0.001 * static_cast<double>(declare_parameter<int>(
                "graph_maximum_depth_jump_mm", semantic_vision::kDefaultGraphMaximumDepthJumpMm));
    config.minimum_component_points =
      static_cast<std::size_t>(declare_parameter<int>("minimum_component_points", 16));
    config.minimum_component_surface_area_m2 =
      declare_parameter<double>("minimum_component_surface_area_m2", 0.0005);
    config.pca_normal_observability_ratio =
      declare_parameter<double>("pca_normal_observability_ratio", 0.08);
    config.pca_degeneracy_ratio = declare_parameter<double>("pca_degeneracy_ratio", 0.08);
    const Status status = config.validate();
    if (!status.is_ok()) {
      throw std::runtime_error(status.message());
    }
    geometry_config_ = config;
    return config;
  }

  rcl_interfaces::msg::SetParametersResult update_filter_parameters(
    const std::vector<rclcpp::Parameter> & parameters)
  {
    SemanticSurfletGeometryConfig candidate = geometry_config_;
    double minimum_surface_area_m2 = minimum_surface_area_m2_;
    bool processing_enabled = processing_enabled_.load();
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    for (const rclcpp::Parameter & parameter : parameters) {
      const std::string & name = parameter.get_name();
      if (name == "processing_enabled") {
        if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_BOOL) {
          result.successful = false;
          result.reason = "processing_enabled must be a boolean";
          return result;
        }
        processing_enabled = parameter.as_bool();
      } else if (name == "graph_erosion_layers" || name == "graph_maximum_depth_jump_mm") {
        if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER) {
          result.successful = false;
          result.reason = name + " must be an integer";
          return result;
        }
        const std::int64_t integer_value = parameter.as_int();
        if (integer_value < 0 || integer_value > std::numeric_limits<int>::max()) {
          result.successful = false;
          result.reason = name + " is outside the supported integer range";
          return result;
        }
        const int value = static_cast<int>(integer_value);
        if (name == "graph_erosion_layers") {
          candidate.support_graph.erosion_layers = value;
        } else {
          candidate.support_graph.maximum_depth_jump_m = 0.001 * static_cast<double>(value);
        }
      } else if (name == "minimum_surface_area_m2" || name == "minimum_component_surface_area_m2") {
        if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
          result.successful = false;
          result.reason = name + " must be a double";
          return result;
        }
        if (name == "minimum_surface_area_m2") {
          minimum_surface_area_m2 = parameter.as_double();
        } else {
          candidate.minimum_component_surface_area_m2 = parameter.as_double();
        }
      }
    }

    const Status config_status = candidate.validate();
    if (!config_status.is_ok()) {
      result.successful = false;
      result.reason = config_status.message();
      return result;
    }
    if (
      !std::isfinite(minimum_surface_area_m2) || minimum_surface_area_m2 < 0.0 ||
      minimum_surface_area_m2 > 0.01) {
      result.successful = false;
      result.reason = "minimum_surface_area_m2 must be between 0 and 0.01";
      return result;
    }

    const bool processing_changed = processing_enabled != processing_enabled_.load();
    processing_enabled_.store(processing_enabled);
    if (processing_changed) {
      rgb_cache_.clear();
      depth_cache_.clear();
      pending_instances_.clear();
      RCLCPP_INFO(get_logger(), "Surflet processing %s", processing_enabled ? "enabled" : "paused");
    }
    geometry_config_ = candidate;
    geometry_builder_ = SemanticSurfletGeometryBuilder(geometry_config_);
    minimum_surface_area_m2_ = minimum_surface_area_m2;
    RCLCPP_INFO(
      get_logger(),
      "Active surflet filters: minimum_area_cm2=%.1f "
      "minimum_component_area_cm2=%.1f graph_layers=%d "
      "graph_maximum_depth_jump_mm=%.0f",
      minimum_surface_area_m2_ * 10000.0,
      geometry_config_.minimum_component_surface_area_m2 * 10000.0,
      geometry_config_.support_graph.erosion_layers,
      1000.0 * geometry_config_.support_graph.maximum_depth_jump_m);
    return result;
  }

  void subscribe_rgb_stream(const std::string & rgb_topic, const std::string & transport)
  {
    if (transport == "shm") {
      const std::string rgb_base = shm_base_topic(rgb_topic);
      rgb_shm_subscriber_ = std::make_unique<rpp_camera_shm::ShmFrameSubscriber>(
        this, rgb_base + "/shm/region", rgb_base + "/shm/frame",
        [this](
          const rpp_camera_msgs::msg::SharedMemoryFrame & frame,
          const rpp_camera_shm::ShmFrameView & view) {
          if (!processing_enabled_.load()) {
            return;
          }
          const sensor_msgs::msg::Image::SharedPtr image = shm_frame_to_rgb_image(frame, view);
          if (!image) {
            RCLCPP_WARN_THROTTLE(
              get_logger(), *get_clock(), 2000, "surflet: dropped color shm frame (format '%s')",
              view.pixel_format.c_str());
            return;
          }
          receive_rgb_frame(image);
        });
      return;
    }
    const rclcpp::QoS frame_qos = rclcpp::SensorDataQoS().keep_last(10);
    if (transport == "compressed") {
      rgb_transport_subscriber_ = image_transport::create_subscription(
        this, rgb_topic,
        [this](sensor_msgs::msg::Image::ConstSharedPtr message) { on_rgb_image(message); },
        "compressed", frame_qos.get_rmw_qos_profile());
      return;
    }
    rgb_image_subscription_ = create_subscription<sensor_msgs::msg::Image>(
      rgb_topic, frame_qos,
      [this](sensor_msgs::msg::Image::ConstSharedPtr message) { on_rgb_image(message); });
  }

  void subscribe_depth_stream(const std::string & depth_topic, const std::string & transport)
  {
    if (transport == "shm") {
      const std::string depth_base = shm_base_topic(depth_topic);
      depth_shm_subscriber_ = std::make_unique<rpp_camera_shm::ShmFrameSubscriber>(
        this, depth_base + "/shm/region", depth_base + "/shm/frame",
        [this](
          const rpp_camera_msgs::msg::SharedMemoryFrame & frame,
          const rpp_camera_shm::ShmFrameView & view) {
          if (!processing_enabled_.load()) {
            return;
          }
          const sensor_msgs::msg::Image::SharedPtr image = shm_frame_to_depth_image(frame, view);
          if (!image) {
            RCLCPP_WARN_THROTTLE(
              get_logger(), *get_clock(), 2000, "surflet: dropped depth shm frame (format '%s')",
              view.pixel_format.c_str());
            return;
          }
          receive_depth_frame(image);
        });
      return;
    }
    const rclcpp::QoS frame_qos = rclcpp::SensorDataQoS().keep_last(10);
    if (transport == "compressed") {
      depth_transport_subscriber_ = image_transport::create_subscription(
        this, depth_topic,
        [this](sensor_msgs::msg::Image::ConstSharedPtr message) { on_depth_image(message); },
        "compressedDepth", frame_qos.get_rmw_qos_profile());
      return;
    }
    depth_image_subscription_ = create_subscription<sensor_msgs::msg::Image>(
      depth_topic, frame_qos,
      [this](sensor_msgs::msg::Image::ConstSharedPtr message) { on_depth_image(message); });
  }

  void on_rgb_image(const sensor_msgs::msg::Image::ConstSharedPtr & message)
  {
    if (!processing_enabled_.load()) {
      return;
    }
    const sensor_msgs::msg::Image::SharedPtr image = image_message_to_rgb_image(*message);
    if (!image) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "surflet: dropped color image (encoding '%s'; expected rgb8, bgr8, "
        "rgba8 or bgra8)",
        message->encoding.c_str());
      return;
    }
    receive_rgb_frame(image);
  }

  void on_depth_image(const sensor_msgs::msg::Image::ConstSharedPtr & message)
  {
    if (!processing_enabled_.load()) {
      return;
    }
    const sensor_msgs::msg::Image::SharedPtr image = image_message_to_depth_image(*message);
    if (!image) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "surflet: dropped depth image (encoding '%s'; expected 16UC1 or "
        "mono16, little-endian)",
        message->encoding.c_str());
      return;
    }
    receive_depth_frame(image);
  }

  void receive_rgb_frame(const sensor_msgs::msg::Image::SharedPtr & image)
  {
    cache_image(image, sensor_msgs::image_encodings::RGB8, rgb_cache_);
    retry_pending_instances();
  }

  void receive_depth_frame(const sensor_msgs::msg::Image::SharedPtr & image)
  {
    cache_image(image, sensor_msgs::image_encodings::TYPE_16UC1, depth_cache_);
  }

  void cache_image(
    sensor_msgs::msg::Image::ConstSharedPtr message, const std::string & encoding,
    std::deque<CachedImage> & cache)
  {
    const bool rgb_compatible = message && encoding == sensor_msgs::image_encodings::RGB8 &&
                                (message->encoding == sensor_msgs::image_encodings::RGB8 ||
                                 message->encoding == sensor_msgs::image_encodings::BGR8 ||
                                 message->encoding == sensor_msgs::image_encodings::BGRA8);
    if (!message || (!rgb_compatible && message->encoding != encoding)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "Surflet source image does not use required encoding %s",
        encoding.c_str());
      return;
    }
    CachedImage entry;
    entry.header = message->header;
    entry.stamp = stamp_ns(message->header.stamp);
    entry.message = std::move(message);
    cache.push_back(std::move(entry));
    while (cache.size() > image_cache_frames_) {
      cache.pop_front();
    }
  }

  void receive_camera_info(const sensor_msgs::msg::CameraInfo & message)
  {
    if (message.width == 0U || message.height == 0U || message.header.frame_id.empty()) {
      return;
    }
    const std::string identity = calibration_text(message);
    std::string fingerprint;
    const Status hash_status = Sha256Calculator().text(identity, fingerprint);
    if (!hash_status.is_ok()) {
      RCLCPP_ERROR(get_logger(), "%s", hash_status.message().c_str());
      return;
    }
    if (!calibration_fingerprint_.empty() && calibration_fingerprint_ != fingerprint) {
      ++calibration_epoch_;
      rgb_cache_.clear();
      depth_cache_.clear();
    }
    camera_info_ = message;
    calibration_fingerprint_ = fingerprint;
    if (calibration_epoch_ == 0U) {
      calibration_epoch_ = 1U;
    }
  }

  const CachedImage * find_rgb(std::int64_t target) const
  {
    for (auto iterator = rgb_cache_.rbegin(); iterator != rgb_cache_.rend(); ++iterator) {
      if (iterator->stamp == target) {
        return &(*iterator);
      }
    }
    return nullptr;
  }

  const CachedImage * find_depth(std::int64_t target) const
  {
    const CachedImage * best = nullptr;
    std::int64_t best_difference = std::numeric_limits<std::int64_t>::max();
    for (const CachedImage & candidate : depth_cache_) {
      const std::int64_t difference = std::llabs(candidate.stamp - target);
      if (
        difference < best_difference ||
        (difference == best_difference && best != nullptr && candidate.stamp < best->stamp)) {
        best = &candidate;
        best_difference = difference;
      }
    }
    return best_difference <= max_depth_skew_ns_ ? best : nullptr;
  }

  Status make_calibration(
    const cv::Size & source_size, const std::string & optical_frame,
    CameraCalibration & output) const
  {
    if (
      camera_info_.width != static_cast<std::uint32_t>(source_size.width) ||
      camera_info_.height != static_cast<std::uint32_t>(source_size.height) ||
      camera_info_.header.frame_id != optical_frame ||
      (camera_info_.distortion_model != "plumb_bob" &&
       camera_info_.distortion_model != "inverse_brown_conrady") ||
      camera_info_.d.size() < 5U) {
      return Status::error(
        StatusCode::kInvalidArgument, "RGB, depth, optical frame, and CameraInfo do not match");
    }
    output.width = source_size.width;
    output.height = source_size.height;
    output.fx = camera_info_.k[0];
    output.fy = camera_info_.k[4];
    output.cx = camera_info_.k[2];
    output.cy = camera_info_.k[5];
    return output.validate();
  }

  void retry_pending_instances()
  {
    while (!pending_instances_.empty()) {
      const auto message = pending_instances_.front();
      const std::int64_t source_stamp = stamp_ns(message->header.stamp);
      if (find_rgb(source_stamp) == nullptr) {
        return;
      }
      pending_instances_.pop_front();
      receive_instances(message, false);
    }
  }

  void receive_instances(
    semantic_vision_msgs::msg::VisionInstanceArray::ConstSharedPtr message, bool count_received)
  {
    if (!message) {
      return;
    }
    if (count_received) {
      ++received_instance_arrays_;
    }
    const auto & instances = *message;
    const std::int64_t source_stamp = stamp_ns(instances.header.stamp);
    const CachedImage * rgb = find_rgb(source_stamp);
    if (rgb == nullptr) {
      if (count_received && pending_instances_.size() < 2U) {
        pending_instances_.push_back(std::move(message));
      } else {
        ++dropped_missing_rgb_;
      }
      return;
    }
    const CachedImage * depth = find_depth(source_stamp);
    if (depth == nullptr) {
      ++dropped_missing_depth_;
      return;
    }
    cv_bridge::CvImageConstPtr rgb_view;
    cv_bridge::CvImageConstPtr depth_view;
    try {
      rgb_view = cv_bridge::toCvShare(rgb->message, sensor_msgs::image_encodings::RGB8);
      depth_view = cv_bridge::toCvShare(depth->message, sensor_msgs::image_encodings::TYPE_16UC1);
    } catch (const cv_bridge::Exception & error) {
      ++dropped_geometry_mismatch_;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "Cannot decode matched surflet source image: %s",
        error.what());
      return;
    }
    const cv::Mat & rgb_image = rgb_view->image;
    const cv::Mat & depth_image = depth_view->image;
    if (
      rgb_image.size() != depth_image.size() || rgb->header.frame_id != depth->header.frame_id ||
      instances.source_width != static_cast<std::uint32_t>(rgb_image.cols) ||
      instances.source_height != static_cast<std::uint32_t>(rgb_image.rows)) {
      ++dropped_geometry_mismatch_;
      return;
    }
    CameraCalibration calibration;
    const Status calibration_status =
      make_calibration(rgb_image.size(), rgb->header.frame_id, calibration);
    if (!calibration_status.is_ok()) {
      ++dropped_geometry_mismatch_;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "%s", calibration_status.message().c_str());
      return;
    }

    const auto started = std::chrono::steady_clock::now();
    semantic_vision_msgs::msg::SemanticSurfletArray output =
      make_output_array(instances, *rgb, *depth, source_stamp);

    for (std::size_t index = 0U; index < instances.instances.size(); ++index) {
      semantic_vision_msgs::msg::SemanticSurflet surflet;
      if (build_surflet_message(
            instances.instances[index], index, rgb_image, depth_image, calibration, output.header,
            output.depth_header, surflet)) {
        output.surflets.push_back(std::move(surflet));
      }
    }
    ++published_surflet_arrays_;
    output.received_instance_arrays = received_instance_arrays_;
    output.published_surflet_arrays = published_surflet_arrays_;
    output.dropped_missing_rgb = dropped_missing_rgb_;
    output.dropped_missing_depth = dropped_missing_depth_;
    output.dropped_skew = dropped_skew_;
    output.dropped_geometry_mismatch = dropped_geometry_mismatch_;
    output.geometry_ms = static_cast<float>(
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started)
        .count());
    publisher_->publish(output);
  }

  semantic_vision_msgs::msg::SemanticSurfletArray make_output_array(
    const semantic_vision_msgs::msg::VisionInstanceArray & instances, const CachedImage & rgb,
    const CachedImage & depth, std::int64_t source_stamp) const
  {
    semantic_vision_msgs::msg::SemanticSurfletArray output;
    output.header = instances.header;
    output.stream_id = stream_id_;
    output.optical_frame_id = rgb.header.frame_id;
    output.model_name = instances.model_name;
    output.precision = instances.precision;
    output.device = instances.device;
    output.imgsz = instances.imgsz;
    output.profile_generation = instances.profile_generation;
    output.mask_erosion_pixels = instances.mask_erosion_pixels;
    output.minimum_inference_interval_ms = instances.minimum_inference_interval_ms;
    output.scheduling_policy = instances.scheduling_policy;
    output.capture_cohort_id = instances.capture_cohort_id;
    output.capture_cohort_size = instances.capture_cohort_size;
    output.capture_cohort_index = instances.capture_cohort_index;
    output.capture_cohort_span_ms = instances.capture_cohort_span_ms;
    output.class_manifest_id = instances.class_manifest_id;
    output.class_manifest_sha256 = instances.class_manifest_sha256;
    output.depth_header = depth.header;
    output.depth_skew_ns = depth.stamp - source_stamp;
    output.camera_info = camera_info_;
    output.calibration_sha256 = calibration_fingerprint_;
    output.calibration_epoch = calibration_epoch_;
    output.depth_scale_m = static_cast<float>(depth_scale_m_);
    output.continuity_absolute_floor_m = geometry_config_.continuity.absolute_floor_m;
    output.continuity_inverse_depth_jump_m_inv =
      geometry_config_.continuity.inverse_depth_jump_m_inv;
    output.graph_erosion_layers =
      static_cast<std::uint32_t>(geometry_config_.support_graph.erosion_layers);
    output.graph_maximum_depth_jump_mm = static_cast<std::uint32_t>(
      std::lround(1000.0 * geometry_config_.support_graph.maximum_depth_jump_m));
    output.pca_normal_observability_ratio =
      static_cast<float>(geometry_config_.pca_normal_observability_ratio);
    output.pca_degeneracy_ratio = static_cast<float>(geometry_config_.pca_degeneracy_ratio);
    output.image_border_margin_pixels = static_cast<std::uint32_t>(image_border_margin_pixels_);
    output.minimum_surface_area_m2 = minimum_surface_area_m2_;
    output.minimum_component_surface_area_m2 = geometry_config_.minimum_component_surface_area_m2;
    output.support_policy_identity = semantic_surflet_support_policy_identity();
    return output;
  }

  bool build_surflet_message(
    const semantic_vision_msgs::msg::VisionInstance & instance, std::size_t observation_index,
    const cv::Mat & rgb_image, const cv::Mat & depth_image, const CameraCalibration & calibration,
    const std_msgs::msg::Header & rgb_header, const std_msgs::msg::Header & depth_header,
    semantic_vision_msgs::msg::SemanticSurflet & surflet) const
  {
    if (
      !instance.has_mask || instance.roi_width == 0U || instance.roi_height == 0U ||
      instance.roi_width > static_cast<std::uint32_t>(std::numeric_limits<int>::max()) ||
      instance.roi_height > static_cast<std::uint32_t>(std::numeric_limits<int>::max()) ||
      instance.pre_erosion_mask.width != instance.roi_width ||
      instance.pre_erosion_mask.height != instance.roi_height ||
      instance.eroded_mask.width != instance.roi_width ||
      instance.eroded_mask.height != instance.roi_height) {
      return false;
    }
    cv::Mat pre_erosion_mask;
    try {
      pre_erosion_mask =
        cv_bridge::toCvCopy(instance.pre_erosion_mask, sensor_msgs::image_encodings::MONO8)->image;
    } catch (const cv_bridge::Exception &) {
      return false;
    }
    SourcePixelRoi source_roi;
    source_roi.x = instance.roi_x;
    source_roi.y = instance.roi_y;
    source_roi.width = static_cast<int>(instance.roi_width);
    source_roi.height = static_cast<int>(instance.roi_height);
    if (
      source_roi.x < 0 || source_roi.y < 0 || source_roi.x > rgb_image.cols - source_roi.width ||
      source_roi.y > rgb_image.rows - source_roi.height) {
      return false;
    }

    SemanticSurfletGeometry geometry;
    const Status geometry_status = geometry_builder_.build(
      rgb_image, pre_erosion_mask, depth_image, source_roi, calibration,
      static_cast<float>(depth_scale_m_), geometry);
    const bool surface_area_too_small =
      geometry_status.is_ok() && minimum_surface_area_m2_ > 0.0 &&
      geometry.visible_surface_area_m2 <= minimum_surface_area_m2_;
    SourceMaskContainment containment;
    measure_source_mask_containment(
      pre_erosion_mask, source_roi, rgb_image.cols, rgb_image.rows, image_border_margin_pixels_,
      containment);

    surflet = semantic_vision_msgs::msg::SemanticSurflet();
    surflet.observation_id = static_cast<std::uint32_t>(observation_index);
    surflet.class_id = instance.observed_class_id;
    surflet.class_name = instance.observed_class_name;
    surflet.confidence = instance.observed_confidence;
    surflet.bbox_xyxy = instance.bbox_xyxy;
    surflet.image_containment = static_cast<std::uint8_t>(containment.containment);
    surflet.image_border_distance_pixels = containment.minimum_border_distance_pixels;
    surflet.surface_area_too_small = surface_area_too_small;
    surflet.roi_x = geometry.evidence_roi.x;
    surflet.roi_y = geometry.evidence_roi.y;
    surflet.roi_width = static_cast<std::uint32_t>(geometry.evidence_roi.width);
    surflet.roi_height = static_cast<std::uint32_t>(geometry.evidence_roi.height);
    surflet.rgb_patch =
      image_message(rgb_header, sensor_msgs::image_encodings::RGB8, geometry.rgb_patch);
    surflet.support_state_patch =
      image_message(rgb_header, sensor_msgs::image_encodings::MONO8, geometry.support_state_patch);
    surflet.accepted_depth_patch = image_message(
      depth_header, sensor_msgs::image_encodings::TYPE_16UC1, geometry.accepted_depth_patch);
    surflet.geometry_valid = geometry_status.is_ok();
    surflet.geometry_status = geometry_status.is_ok() ? "ok" : geometry_status.message();
    surflet.mask_pixel_count = static_cast<std::uint32_t>(geometry.mask_pixel_count);
    surflet.raw_depth_valid_count = static_cast<std::uint32_t>(geometry.raw_depth_valid_count);
    surflet.local_support_count = static_cast<std::uint32_t>(geometry.local_support_count);
    surflet.accepted_image_area_px2 = static_cast<std::uint32_t>(geometry.accepted_image_area_px2);
    surflet.rejected_point_count = static_cast<std::uint32_t>(geometry.rejected_point_count);
    surflet.missing_depth_count = static_cast<std::uint32_t>(geometry.missing_depth_count);
    surflet.component_count = static_cast<std::uint32_t>(geometry.component_count);
    surflet.depth_valid_fraction = static_cast<float>(geometry.depth_valid_fraction);
    surflet.dominant_component_fraction = static_cast<float>(geometry.dominant_component_fraction);
    surflet.visible_surface_area_m2 = geometry.visible_surface_area_m2;
    surflet.camera_projected_area_m2 = geometry.camera_projected_area_m2;
    surflet.visible_surface_triangle_count =
      static_cast<std::uint32_t>(geometry.visible_surface_triangle_count);
    surflet.raw_measured_aabb_valid = geometry.raw_measured_aabb_valid;
    surflet.raw_measured_aabb_min = point_message(geometry.raw_measured_aabb_min);
    surflet.raw_measured_aabb_max = point_message(geometry.raw_measured_aabb_max);
    surflet.raw_measured_aabb_center = point_message(geometry.raw_measured_aabb_center);
    if (geometry_status.is_ok()) {
      populate_valid_geometry(geometry, surflet);
    }
    return true;
  }

  static void populate_valid_geometry(
    const SemanticSurfletGeometry & geometry, semantic_vision_msgs::msg::SemanticSurflet & surflet)
  {
    surflet.arithmetic_surface_centroid = point_message(geometry.arithmetic_surface_centroid);
    surflet.surface_geometric_median = point_message(geometry.surface_geometric_median);
    surflet.surface_geometric_median_converged = geometry.surface_geometric_median_converged;
    surflet.surface_geometric_median_iterations =
      static_cast<std::uint32_t>(geometry.surface_geometric_median_iterations);
    surflet.accepted_surface_aabb_min = point_message(geometry.accepted_surface_aabb_min);
    surflet.accepted_surface_aabb_max = point_message(geometry.accepted_surface_aabb_max);
    surflet.accepted_surface_aabb_center = point_message(geometry.accepted_surface_aabb_center);
    for (int axis = 0; axis < 3; ++axis) {
      surflet.pca_eigenvalues[axis] = geometry.pca_eigenvalues[axis];
    }
    surflet.pca_pose.position = surflet.arithmetic_surface_centroid;
    surflet.pca_pose.orientation = quaternion_message(geometry.pca_axes);
    surflet.orientation_confidence = static_cast<float>(geometry.orientation_confidence);
    surflet.normal_observability_score = static_cast<float>(geometry.normal_observability_score);
    surflet.tangent_observability_score = static_cast<float>(geometry.tangent_observability_score);
    surflet.normal_observable = geometry.normal_observable;
    surflet.tangent_observable = geometry.tangent_observable;
    surflet.camera_facing_normal_sign_observable = geometry.camera_facing_normal_sign_observable;
    surflet.normal_axis_source = static_cast<std::uint8_t>(geometry.normal_axis_source);
    surflet.tangent_axis_source = static_cast<std::uint8_t>(geometry.tangent_axis_source);
    surflet.obb_pose.position = point_message(geometry.obb_center);
    surflet.obb_pose.orientation = surflet.pca_pose.orientation;
    surflet.obb_size.x = geometry.obb_size[0];
    surflet.obb_size.y = geometry.obb_size[1];
    surflet.obb_size.z = geometry.obb_size[2];
  }

  std::string stream_id_;
  double depth_scale_m_ = 0.001;
  std::int64_t max_depth_skew_ns_ = 50000000LL;
  std::size_t image_cache_frames_ = 32U;
  int image_border_margin_pixels_ = 3;
  double minimum_surface_area_m2_ = 0.0015;
  std::atomic<bool> processing_enabled_{true};
  SemanticSurfletGeometryConfig geometry_config_;
  SemanticSurfletGeometryBuilder geometry_builder_;
  std::deque<CachedImage> rgb_cache_;
  std::deque<CachedImage> depth_cache_;
  std::deque<semantic_vision_msgs::msg::VisionInstanceArray::ConstSharedPtr> pending_instances_;
  sensor_msgs::msg::CameraInfo camera_info_;
  std::string calibration_fingerprint_;
  std::uint64_t calibration_epoch_ = 0U;
  std::uint64_t received_instance_arrays_ = 0U;
  std::uint64_t published_surflet_arrays_ = 0U;
  std::uint64_t dropped_missing_rgb_ = 0U;
  std::uint64_t dropped_missing_depth_ = 0U;
  std::uint64_t dropped_skew_ = 0U;
  std::uint64_t dropped_geometry_mismatch_ = 0U;
  std::unique_ptr<rpp_camera_shm::ShmFrameSubscriber> rgb_shm_subscriber_;
  std::unique_ptr<rpp_camera_shm::ShmFrameSubscriber> depth_shm_subscriber_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr rgb_image_subscription_;
  image_transport::Subscriber rgb_transport_subscriber_;
  image_transport::Subscriber depth_transport_subscriber_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_image_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_subscription_;
  rclcpp::Subscription<semantic_vision_msgs::msg::VisionInstanceArray>::SharedPtr
    instances_subscription_;
  rclcpp::Publisher<semantic_vision_msgs::msg::SemanticSurfletArray>::SharedPtr publisher_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_handle_;
};

}  // namespace semantic_vision

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<semantic_vision::SemanticSurfletNode>());
  } catch (const std::exception & error) {
    std::cerr << "semantic_surflet_node: " << error.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
