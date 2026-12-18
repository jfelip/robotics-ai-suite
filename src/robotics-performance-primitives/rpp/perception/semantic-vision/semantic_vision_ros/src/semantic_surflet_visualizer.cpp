// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <tf2_ros/transform_broadcaster.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cv_bridge/cv_bridge.hpp>
#include <deque>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <iostream>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <semantic_vision_msgs/msg/semantic_surflet_array.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <set>
#include <std_msgs/msg/color_rgba.hpp>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "semantic_vision_core/semantic_surflet_geometry.h"
#include "semantic_vision_core/semantic_surflet_visual_geometry.h"
#include "semantic_vision_core/semantic_surflet_visualization.h"
#include "semantic_vision_core/stable_palette.h"
#include "semantic_vision_ros/semantic_surflet_rejection_renderer.h"

namespace semantic_vision
{
namespace
{

std_msgs::msg::ColorRGBA color(float red, float green, float blue, float alpha)
{
  std_msgs::msg::ColorRGBA output;
  output.r = red;
  output.g = green;
  output.b = blue;
  output.a = alpha;
  return output;
}

std_msgs::msg::ColorRGBA palette_color(const StablePalette & palette, int class_id, float alpha)
{
  const cv::Vec3b rgb = palette.class_rgb(class_id);
  return color(
    static_cast<float>(rgb[0]) / 255.0F, static_cast<float>(rgb[1]) / 255.0F,
    static_cast<float>(rgb[2]) / 255.0F, alpha);
}

geometry_msgs::msg::Point point(double x, double y, double z)
{
  geometry_msgs::msg::Point output;
  output.x = x;
  output.y = y;
  output.z = z;
  return output;
}

cv::Vec3d vector(const geometry_msgs::msg::Point & value)
{
  return cv::Vec3d(value.x, value.y, value.z);
}

std::string label_token(const std::string & value)
{
  std::string output = value;
  std::replace_if(
    output.begin(), output.end(),
    [](unsigned char character) { return std::isspace(character) != 0; }, '_');
  return output;
}

cv::Vec3d rotate(const geometry_msgs::msg::Quaternion & quaternion, const cv::Vec3d & value)
{
  const cv::Vec3d q(quaternion.x, quaternion.y, quaternion.z);
  const cv::Vec3d temporary = 2.0 * q.cross(value);
  return value + quaternion.w * temporary + q.cross(temporary);
}

std::string class_slug(const std::string & name)
{
  std::string output;
  output.reserve(name.size());
  for (const char character : name) {
    if (
      (character >= 'a' && character <= 'z') || (character >= 'A' && character <= 'Z') ||
      (character >= '0' && character <= '9')) {
      output.push_back(character);
    } else {
      output.push_back('_');
    }
  }
  return output.empty() ? "object" : output;
}

visualization_msgs::msg::Marker base_marker(
  const std_msgs::msg::Header & header, const std::string & marker_namespace, int id, int type)
{
  visualization_msgs::msg::Marker marker;
  marker.header = header;
  marker.ns = marker_namespace;
  marker.id = id;
  marker.type = type;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose.orientation.w = 1.0;
  return marker;
}

visualization_msgs::msg::Marker delete_marker(
  const std_msgs::msg::Header & header, const std::string & marker_namespace, int id)
{
  visualization_msgs::msg::Marker marker;
  marker.header = header;
  marker.ns = marker_namespace;
  marker.id = id;
  marker.action = visualization_msgs::msg::Marker::DELETE;
  return marker;
}

void append_box_lines(
  const std::array<cv::Vec3d, 8> & corners, visualization_msgs::msg::Marker & marker)
{
  const std::array<std::array<int, 2>, 12> edges{{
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
  for (const auto & edge : edges) {
    const cv::Vec3d & first = corners[static_cast<std::size_t>(edge[0])];
    const cv::Vec3d & second = corners[static_cast<std::size_t>(edge[1])];
    marker.points.push_back(point(first[0], first[1], first[2]));
    marker.points.push_back(point(second[0], second[1], second[2]));
  }
}

void append_dashed_box_lines(
  const std::array<cv::Vec3d, 8> & corners, const double dash_length_m, const double gap_length_m,
  visualization_msgs::msg::Marker & marker)
{
  const std::array<std::array<int, 2>, 12> edges{{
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
  std::vector<SemanticSurfletVisualPoint> segments;
  for (const auto & edge : edges) {
    const cv::Vec3d & first = corners[static_cast<std::size_t>(edge[0])];
    const cv::Vec3d & second = corners[static_cast<std::size_t>(edge[1])];
    append_dashed_line_segments(
      segments, first[0], first[1], first[2], second[0], second[1], second[2], dash_length_m,
      gap_length_m);
  }
  marker.points.reserve(marker.points.size() + segments.size());
  for (const SemanticSurfletVisualPoint & segment : segments) {
    marker.points.push_back(point(segment.x, segment.y, segment.z));
  }
}

std::array<cv::Vec3d, 8> axis_aligned_corners(
  const geometry_msgs::msg::Point & minimum, const geometry_msgs::msg::Point & maximum)
{
  std::array<cv::Vec3d, 8> corners;
  for (int index = 0; index < 8; ++index) {
    corners[static_cast<std::size_t>(index)] = cv::Vec3d(
      (index & 1) == 0 ? minimum.x : maximum.x, (index & 2) == 0 ? minimum.y : maximum.y,
      (index & 4) == 0 ? minimum.z : maximum.z);
  }
  return corners;
}

std::array<cv::Vec3d, 8> oriented_corners(
  const semantic_vision_msgs::msg::SemanticSurflet & surflet)
{
  const cv::Vec3d center = vector(surflet.obb_pose.position);
  const cv::Vec3d half(
    0.5 * surflet.obb_size.x, 0.5 * surflet.obb_size.y, 0.5 * surflet.obb_size.z);
  std::array<cv::Vec3d, 8> corners;
  for (int index = 0; index < 8; ++index) {
    const cv::Vec3d local(
      (index & 1) == 0 ? -half[0] : half[0], (index & 2) == 0 ? -half[1] : half[1],
      (index & 4) == 0 ? -half[2] : half[2]);
    corners[static_cast<std::size_t>(index)] = center + rotate(surflet.obb_pose.orientation, local);
  }
  return corners;
}

void apply_marker_lifetime(visualization_msgs::msg::Marker & marker, double lifetime_s)
{
  const int32_t seconds = static_cast<int32_t>(lifetime_s);
  const uint32_t nanoseconds =
    static_cast<uint32_t>((lifetime_s - static_cast<double>(seconds)) * 1.0e9);
  marker.lifetime.sec = seconds;
  marker.lifetime.nanosec = nanoseconds;
}

void append_delete_markers(
  const std_msgs::msg::Header & header, const std::string & marker_namespace,
  const std::set<int> & previous_ids, const std::set<int> & current_ids,
  visualization_msgs::msg::MarkerArray & markers)
{
  for (const int id : previous_ids) {
    if (current_ids.find(id) == current_ids.end()) {
      markers.markers.push_back(delete_marker(header, marker_namespace, id));
    }
  }
}

}  // namespace

class SemanticSurfletVisualizer final : public rclcpp::Node
{
public:
  SemanticSurfletVisualizer() : Node("semantic_surflet_visualizer")
  {
    const std::string input_topic = declare_parameter<std::string>("input_topic", "");
    const std::string axes_marker_topic = declare_parameter<std::string>("axes_marker_topic", "");
    const std::string ray_marker_topic = declare_parameter<std::string>("ray_marker_topic", "");
    const std::string label_marker_topic = declare_parameter<std::string>("label_marker_topic", "");
    const std::string mesh_marker_topic = declare_parameter<std::string>("mesh_marker_topic", "");
    const std::string coarse_mesh_marker_topic =
      declare_parameter<std::string>("coarse_mesh_marker_topic", "");
    const std::string aabb_marker_topic = declare_parameter<std::string>("aabb_marker_topic", "");
    const std::string obb_marker_topic = declare_parameter<std::string>("obb_marker_topic", "");
    const std::string centers_marker_topic =
      declare_parameter<std::string>("centers_marker_topic", "");
    const std::string mask_image_topic = declare_parameter<std::string>("mask_image_topic", "");
    const std::string mask_camera_info_topic =
      declare_parameter<std::string>("mask_camera_info_topic", "");
    source_image_topic_ = declare_parameter<std::string>("source_image_topic", "");
    const std::string rejection_image_topic =
      declare_parameter<std::string>("rejection_image_topic", "");
    input_queue_capacity_ =
      static_cast<std::size_t>(declare_parameter<int>("input_queue_capacity", 32));
    mask_overlay_alpha_ = declare_parameter<int>("mask_overlay_alpha", 180);
    rejection_render_options_.support_alpha =
      static_cast<float>(declare_parameter<double>("rejection_overlay_alpha", 0.55));
    rejection_render_options_.source_support_alpha =
      static_cast<float>(declare_parameter<double>("rejection_source_alpha", 0.10));
    style_.axis_length_m = declare_parameter<double>("axis_length_m", 0.045);
    style_.axis_line_width_scale = declare_parameter<double>("axis_line_width_scale", 0.25);
    obb_line_width_m_ = declare_parameter<double>("obb_line_width_m", 0.004 / 6.0);
    style_.camera_ray_line_width = declare_parameter<double>("camera_ray_line_width", 0.0005);
    style_.camera_ray_dash_length_m = declare_parameter<double>("camera_ray_dash_length_m", 0.01);
    style_.camera_ray_gap_length_m = declare_parameter<double>("camera_ray_gap_length_m", 0.005);
    style_.accepted_aabb_dash_length_m =
      declare_parameter<double>("accepted_aabb_dash_length_m", 0.002);
    style_.accepted_aabb_gap_length_m =
      declare_parameter<double>("accepted_aabb_gap_length_m", 0.001);
    style_.marker_lifetime_s = declare_parameter<double>("marker_lifetime_s", 2.0);
    mesh_marker_lifetime_s_ = declare_parameter<double>("mesh_marker_lifetime_s", 5.0);
    mesh_grid_stride_ = declare_parameter<int>("mesh_grid_stride", 2);
    publish_normal_topics_ = declare_parameter<bool>("publish_normal_topics", false);
    publish_debug_topics_ = declare_parameter<bool>("publish_debug_topics", false);
    publish_diagnostic_tf_ = declare_parameter<bool>("publish_diagnostic_tf", true);
    stale_cleanup_period_s_ = declare_parameter<double>("stale_cleanup_period_s", 0.25);
    if (
      input_topic.empty() || axes_marker_topic.empty() || ray_marker_topic.empty() ||
      label_marker_topic.empty() || mesh_marker_topic.empty() || coarse_mesh_marker_topic.empty() ||
      aabb_marker_topic.empty() || obb_marker_topic.empty() || centers_marker_topic.empty() ||
      mask_image_topic.empty() || mask_camera_info_topic.empty() || source_image_topic_.empty() ||
      rejection_image_topic.empty() || input_queue_capacity_ < 2U || input_queue_capacity_ > 64U ||
      mask_overlay_alpha_ < 1 || mask_overlay_alpha_ > 255 ||
      !std::isfinite(mesh_marker_lifetime_s_) || mesh_marker_lifetime_s_ <= 0.0 ||
      mesh_marker_lifetime_s_ > 10.0 || mesh_grid_stride_ < 1 || mesh_grid_stride_ > 8 ||
      !std::isfinite(obb_line_width_m_) || obb_line_width_m_ <= 0.0 ||
      !std::isfinite(stale_cleanup_period_s_) || stale_cleanup_period_s_ <= 0.0) {
      throw std::runtime_error(
        "surflet visualizer topics are required; invalid visualization parameters");
    }
    const Status rejection_style_status = rejection_render_options_.validate();
    if (!rejection_style_status.is_ok()) {
      throw std::runtime_error(rejection_style_status.message());
    }
    const Status style_status = style_.validate();
    if (!style_status.is_ok()) {
      throw std::runtime_error(style_status.message());
    }

    const rclcpp::QoS input_qos =
      rclcpp::QoS(static_cast<int>(input_queue_capacity_)).reliable().durability_volatile();
    if (!publish_normal_topics_ && !publish_debug_topics_) {
      return;
    }
    subscription_ = create_subscription<semantic_vision_msgs::msg::SemanticSurfletArray>(
      input_topic, input_qos,
      [this](semantic_vision_msgs::msg::SemanticSurfletArray::ConstSharedPtr message) {
        on_surflet_array(std::move(message));
      });
    const rclcpp::QoS small_marker_qos = rclcpp::QoS(1).reliable().durability_volatile();
    const rclcpp::QoS mesh_marker_qos = rclcpp::QoS(1).best_effort().durability_volatile();
    axes_marker_publisher_ =
      create_publisher<visualization_msgs::msg::MarkerArray>(axes_marker_topic, small_marker_qos);
    label_marker_publisher_ =
      create_publisher<visualization_msgs::msg::MarkerArray>(label_marker_topic, small_marker_qos);
    mesh_marker_publisher_ =
      create_publisher<visualization_msgs::msg::MarkerArray>(mesh_marker_topic, mesh_marker_qos);
    coarse_mesh_marker_publisher_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      coarse_mesh_marker_topic, mesh_marker_qos);
    obb_marker_publisher_ =
      create_publisher<visualization_msgs::msg::MarkerArray>(obb_marker_topic, small_marker_qos);
    centers_marker_publisher_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      centers_marker_topic, small_marker_qos);
    if (publish_debug_topics_) {
      if (publish_diagnostic_tf_) {
        transform_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
      }
      ray_marker_publisher_ =
        create_publisher<visualization_msgs::msg::MarkerArray>(ray_marker_topic, small_marker_qos);
      aabb_marker_publisher_ =
        create_publisher<visualization_msgs::msg::MarkerArray>(aabb_marker_topic, small_marker_qos);
      mask_image_publisher_ = create_publisher<sensor_msgs::msg::Image>(
        mask_image_topic, rclcpp::SensorDataQoS().keep_last(5));
      mask_camera_info_publisher_ = create_publisher<sensor_msgs::msg::CameraInfo>(
        mask_camera_info_topic, rclcpp::SensorDataQoS().keep_last(5));
      rejection_image_publisher_ = create_publisher<sensor_msgs::msg::Image>(
        rejection_image_topic, rclcpp::SensorDataQoS().keep_last(5));
      stale_cleanup_timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::duration<double>(stale_cleanup_period_s_)),
        [this]() {
          refresh_source_image_subscription();
          cleanup_stale_markers();
        });
    }
  }

private:
  void refresh_source_image_subscription()
  {
    const bool wanted = rejection_image_publisher_->get_subscription_count() > 0U;
    if (wanted && !source_image_subscription_) {
      source_image_subscription_ = create_subscription<sensor_msgs::msg::Image>(
        source_image_topic_, rclcpp::QoS(5).reliable(),
        [this](sensor_msgs::msg::Image::ConstSharedPtr message) {
          on_source_image(std::move(message));
        });
      ++source_subscription_starts_;
    } else if (!wanted && source_image_subscription_) {
      source_image_subscription_.reset();
      source_images_.clear();
      ++source_subscription_stops_;
    }
  }

  void on_source_image(sensor_msgs::msg::Image::ConstSharedPtr message)
  {
    if (rejection_image_publisher_->get_subscription_count() == 0U) {
      source_images_.clear();
      ++skipped_source_images_no_subscriber_;
      return;
    }
    if (source_images_.size() >= input_queue_capacity_) {
      source_images_.pop_front();
      ++dropped_source_images_;
    }
    source_images_.push_back(std::move(message));
  }

  void on_surflet_array(semantic_vision_msgs::msg::SemanticSurfletArray::ConstSharedPtr message)
  {
    ++received_arrays_;
    const std::uint64_t source_sequence = message->published_surflet_arrays;
    if (last_source_sequence_ != 0U && source_sequence != last_source_sequence_ + 1U) {
      if (source_sequence > last_source_sequence_ + 1U) {
        const std::uint64_t missing = source_sequence - last_source_sequence_ - 1U;
        missing_source_arrays_ += missing;
        RCLCPP_ERROR(
          get_logger(),
          "surflet visualization input gap: previous=%lu current=%lu "
          "missing_total=%lu",
          last_source_sequence_, source_sequence, missing_source_arrays_);
      } else {
        ++source_sequence_resets_;
      }
    }
    last_source_sequence_ = source_sequence;
    if (!push_bounded_queue(pending_.size(), input_queue_capacity_)) {
      ++dropped_queue_overflow_;
      RCLCPP_ERROR(
        get_logger(), "surflet visualization queue overflow: received=%lu dropped=%lu",
        received_arrays_, dropped_queue_overflow_);
      return;
    }
    pending_.push_back(std::move(message));
    queue_high_water_mark_ = std::max(queue_high_water_mark_, pending_.size());
    drain_pending();
  }

  void drain_pending()
  {
    while (!pending_.empty()) {
      process_array(*pending_.front());
      pending_.pop_front();
    }
  }

  cv::Vec3d project(
    const semantic_vision_msgs::msg::SemanticSurfletArray & array,
    const semantic_vision_msgs::msg::SemanticSurflet & surflet, int column, int row,
    float depth) const
  {
    const double fx = array.camera_info.k[0];
    const double fy = array.camera_info.k[4];
    const double cx = array.camera_info.k[2];
    const double cy = array.camera_info.k[5];
    const double source_column = static_cast<double>(surflet.roi_x + column);
    const double source_row = static_cast<double>(surflet.roi_y + row);
    return cv::Vec3d(
      (source_column - cx) * static_cast<double>(depth) / fx,
      (source_row - cy) * static_cast<double>(depth) / fy, depth);
  }

  void append_mesh(
    const semantic_vision_msgs::msg::SemanticSurfletArray & array,
    const semantic_vision_msgs::msg::SemanticSurflet & surflet, int id,
    const std::string & marker_namespace, int grid_stride,
    visualization_msgs::msg::MarkerArray & markers, std::set<int> & current_ids) const
  {
    cv::Mat depth_mm;
    cv::Mat depth;
    cv::Mat rgb;
    try {
      depth_mm =
        cv_bridge::toCvCopy(surflet.accepted_depth_patch, sensor_msgs::image_encodings::TYPE_16UC1)
          ->image;
      rgb = cv_bridge::toCvCopy(surflet.rgb_patch, sensor_msgs::image_encodings::RGB8)->image;
    } catch (const cv_bridge::Exception &) {
      return;
    }
    if (depth_mm.size() != rgb.size() || depth_mm.rows < 2 || depth_mm.cols < 2) {
      return;
    }
    depth_mm.convertTo(depth, CV_32FC1, 0.001);
    DepthContinuityPolicy continuity;
    continuity.absolute_floor_m = array.continuity_absolute_floor_m;
    continuity.inverse_depth_jump_m_inv = array.continuity_inverse_depth_jump_m_inv;
    visualization_msgs::msg::Marker mesh = base_marker(
      array.header, marker_namespace, id, visualization_msgs::msg::Marker::TRIANGLE_LIST);
    apply_marker_lifetime(mesh, mesh_marker_lifetime_s_);
    mesh.scale.x = 1.0;
    mesh.scale.y = 1.0;
    mesh.scale.z = 1.0;
    mesh.color = color(1.0F, 1.0F, 1.0F, 0.90F);

    const auto append_vertex = [this, &array, &surflet, &depth, &rgb, &mesh](int column, int row) {
      const float z = depth.at<float>(row, column);
      const cv::Vec3d projected = project(array, surflet, column, row, z);
      mesh.points.push_back(point(projected[0], projected[1], projected[2]));
      const cv::Vec3b measured = rgb.at<cv::Vec3b>(row, column);
      mesh.colors.push_back(color(
        static_cast<float>(measured[0]) / 255.0F, static_cast<float>(measured[1]) / 255.0F,
        static_cast<float>(measured[2]) / 255.0F, 0.90F));
    };
    const std::vector<PixelTriangle> triangles =
      SemanticSurfletVisualGeometry::surface_triangles(depth, continuity, grid_stride);
    for (const PixelTriangle & triangle : triangles) {
      for (const PixelCoordinate & vertex : triangle.vertices) {
        append_vertex(vertex.column, vertex.row);
      }
    }
    if (!mesh.points.empty()) {
      current_ids.insert(id);
      markers.markers.push_back(std::move(mesh));
    }
  }

  void append_raw_measured_aabb(
    const semantic_vision_msgs::msg::SemanticSurfletArray & array,
    const semantic_vision_msgs::msg::SemanticSurflet & surflet, int id,
    visualization_msgs::msg::MarkerArray & aabb_markers, std::set<int> & current_ids) const
  {
    if (!surflet.raw_measured_aabb_valid) {
      return;
    }
    visualization_msgs::msg::Marker aabb = base_marker(
      array.header, "raw_measured_aabb", id, visualization_msgs::msg::Marker::LINE_LIST);
    apply_marker_lifetime(aabb, style_.marker_lifetime_s);
    aabb.scale.x = 0.00045;
    aabb.color = color(0.35F, 0.85F, 1.0F, 0.28F);
    append_box_lines(
      axis_aligned_corners(surflet.raw_measured_aabb_min, surflet.raw_measured_aabb_max), aabb);
    current_ids.insert(id);
    aabb_markers.markers.push_back(std::move(aabb));
  }

  void append_accepted_surface_aabb(
    const semantic_vision_msgs::msg::SemanticSurfletArray & array,
    const semantic_vision_msgs::msg::SemanticSurflet & surflet, int id,
    visualization_msgs::msg::MarkerArray & aabb_markers, std::set<int> & current_ids) const
  {
    visualization_msgs::msg::Marker aabb = base_marker(
      array.header, "accepted_surface_aabb", id, visualization_msgs::msg::Marker::LINE_LIST);
    apply_marker_lifetime(aabb, style_.marker_lifetime_s);
    aabb.scale.x = surflet.surface_area_too_small ? 0.00035 : 0.002 / 3.0;
    const SemanticSurfletVisualColor visual_color = containment_aabb_color(
      static_cast<SourceImageContainment>(surflet.image_containment),
      surflet.surface_area_too_small);
    aabb.color = color(visual_color.red, visual_color.green, visual_color.blue, visual_color.alpha);
    append_dashed_box_lines(
      axis_aligned_corners(surflet.accepted_surface_aabb_min, surflet.accepted_surface_aabb_max),
      style_.accepted_aabb_dash_length_m, style_.accepted_aabb_gap_length_m, aabb);
    current_ids.insert(id);
    aabb_markers.markers.push_back(std::move(aabb));
  }

  void append_obb(
    const semantic_vision_msgs::msg::SemanticSurfletArray & array,
    const semantic_vision_msgs::msg::SemanticSurflet & surflet, int id,
    visualization_msgs::msg::MarkerArray & obb_markers, std::set<int> & current_ids) const
  {
    const std_msgs::msg::ColorRGBA semantic = palette_color(palette_, surflet.class_id, 1.0F);
    visualization_msgs::msg::Marker obb =
      base_marker(array.header, "pca_obb", id, visualization_msgs::msg::Marker::LINE_LIST);
    apply_marker_lifetime(obb, style_.marker_lifetime_s);
    obb.scale.x = obb_line_width_m_;
    obb.color = semantic;
    append_box_lines(oriented_corners(surflet), obb);
    current_ids.insert(id);
    obb_markers.markers.push_back(std::move(obb));
  }

  void append_centers(
    const semantic_vision_msgs::msg::SemanticSurfletArray & array,
    const semantic_vision_msgs::msg::SemanticSurflet & surflet, int id,
    visualization_msgs::msg::MarkerArray & center_markers, std::set<int> & current_ids) const
  {
    const auto append_center = [this, &array, id, &center_markers](
                                 const std::string & marker_namespace,
                                 const geometry_msgs::msg::Point & position, int marker_type,
                                 const std_msgs::msg::ColorRGBA & marker_color) {
      visualization_msgs::msg::Marker marker =
        base_marker(array.header, marker_namespace, id, marker_type);
      apply_marker_lifetime(marker, style_.marker_lifetime_s);
      marker.pose.position = position;
      marker.scale.x = 0.008;
      marker.scale.y = 0.008;
      marker.scale.z = 0.008;
      marker.color = marker_color;
      center_markers.markers.push_back(std::move(marker));
    };
    append_center(
      "arithmetic_surface_centroid", surflet.arithmetic_surface_centroid,
      visualization_msgs::msg::Marker::SPHERE, color(1.0F, 1.0F, 1.0F, 0.90F));
    append_center(
      "surface_geometric_median", surflet.surface_geometric_median,
      visualization_msgs::msg::Marker::CUBE,
      surflet.surface_geometric_median_converged ? color(0.0F, 1.0F, 1.0F, 0.90F)
                                                 : color(0.55F, 0.55F, 0.55F, 0.50F));
    append_center(
      "pca_obb_center", surflet.obb_pose.position, visualization_msgs::msg::Marker::SPHERE,
      palette_color(palette_, surflet.class_id, 0.90F));
    current_ids.insert(id);
  }

  void append_axes_ray_label_and_tf(
    const semantic_vision_msgs::msg::SemanticSurfletArray & array,
    const semantic_vision_msgs::msg::SemanticSurflet & surflet, int id, const std::string & label,
    bool want_axes, bool want_ray, bool want_label,
    visualization_msgs::msg::MarkerArray & axes_markers,
    visualization_msgs::msg::MarkerArray & ray_markers,
    visualization_msgs::msg::MarkerArray & label_markers, std::set<int> & current_axes_ids,
    std::set<int> & current_ray_ids, std::set<int> & current_label_ids,
    std::vector<geometry_msgs::msg::TransformStamped> & transforms) const
  {
    const std_msgs::msg::ColorRGBA semantic = palette_color(palette_, surflet.class_id, 1.0F);
    const cv::Vec3d center = vector(surflet.arithmetic_surface_centroid);
    const double axis_length = style_.axis_length_m;
    if (want_axes) {
      visualization_msgs::msg::Marker axes =
        base_marker(array.header, "pca_axes", id, visualization_msgs::msg::Marker::LINE_LIST);
      apply_marker_lifetime(axes, style_.marker_lifetime_s);
      axes.scale.x =
        compute_pca_axis_line_width(style_.axis_base_line_width, style_.axis_line_width_scale);
      const std::array<cv::Vec3d, 3> basis{
        cv::Vec3d(axis_length, 0.0, 0.0),
        cv::Vec3d(0.0, axis_length, 0.0),
        cv::Vec3d(0.0, 0.0, axis_length),
      };
      const std::array<std_msgs::msg::ColorRGBA, 3> axis_colors{
        color(1.0F, 0.0F, 0.0F, 1.0F),
        color(0.0F, 1.0F, 0.0F, 1.0F),
        color(0.0F, 0.35F, 1.0F, 1.0F),
      };
      for (std::size_t axis = 0U; axis < basis.size(); ++axis) {
        const cv::Vec3d endpoint = center + rotate(surflet.pca_pose.orientation, basis[axis]);
        axes.points.push_back(point(center[0], center[1], center[2]));
        axes.points.push_back(point(endpoint[0], endpoint[1], endpoint[2]));
        axes.colors.push_back(axis_colors[axis]);
        axes.colors.push_back(axis_colors[axis]);
      }
      current_axes_ids.insert(id);
      axes_markers.markers.push_back(std::move(axes));
    }

    if (want_ray) {
      visualization_msgs::msg::Marker ray =
        base_marker(array.header, "camera_rays", id, visualization_msgs::msg::Marker::LINE_LIST);
      apply_marker_lifetime(ray, style_.marker_lifetime_s);
      ray.scale.x = style_.camera_ray_line_width;
      ray.color = semantic;
      ray.color.a = 0.45F;
      std::vector<SemanticSurfletVisualPoint> dashed_points;
      append_dashed_line_segments(
        dashed_points, center[0], center[1], center[2], 0.0, 0.0, 0.0,
        style_.camera_ray_dash_length_m, style_.camera_ray_gap_length_m);
      for (const SemanticSurfletVisualPoint & dashed : dashed_points) {
        ray.points.push_back(point(dashed.x, dashed.y, dashed.z));
      }
      if (!ray.points.empty()) {
        current_ray_ids.insert(id);
        ray_markers.markers.push_back(std::move(ray));
      }
    }

    if (want_label) {
      visualization_msgs::msg::Marker text =
        base_marker(array.header, "labels", id, visualization_msgs::msg::Marker::TEXT_VIEW_FACING);
      apply_marker_lifetime(text, style_.marker_lifetime_s);
      text.pose.position = surflet.arithmetic_surface_centroid;
      text.pose.position.z += 0.04;
      text.scale.z = 0.015;
      text.color = semantic;
      text.text = label;
      current_label_ids.insert(id);
      label_markers.markers.push_back(std::move(text));
    }

    if (want_axes && publish_diagnostic_tf_) {
      geometry_msgs::msg::TransformStamped transform;
      transform.header = array.header;
      transform.child_frame_id = array.stream_id + "_sv_" + class_slug(label);
      transform.transform.translation.x = center[0];
      transform.transform.translation.y = center[1];
      transform.transform.translation.z = center[2];
      transform.transform.rotation = surflet.pca_pose.orientation;
      transforms.push_back(transform);
    }
  }

  bool publish_rejection_overlay(const semantic_vision_msgs::msg::SemanticSurfletArray & message)
  {
    const auto found = std::find_if(
      source_images_.begin(), source_images_.end(),
      [&message](const sensor_msgs::msg::Image::ConstSharedPtr & image) {
        return image->header.stamp.sec == message.header.stamp.sec &&
               image->header.stamp.nanosec == message.header.stamp.nanosec;
      });
    if (found == source_images_.end()) {
      const rclcpp::Time surflet_stamp(message.header.stamp);
      while (!source_images_.empty() &&
             rclcpp::Time(source_images_.front()->header.stamp) < surflet_stamp) {
        source_images_.pop_front();
      }
      ++missing_rejection_source_frames_;
      return false;
    }

    cv::Mat output;
    std_msgs::msg::Header source_header = (*found)->header;
    try {
      output = cv_bridge::toCvCopy(**found, sensor_msgs::image_encodings::RGB8)->image;
    } catch (const cv_bridge::Exception &) {
      source_images_.erase(source_images_.begin(), std::next(found));
      ++invalid_rejection_source_frames_;
      return false;
    }
    source_images_.erase(source_images_.begin(), std::next(found));
    SemanticSurfletRejectionRenderStats stats;
    const Status status =
      rejection_renderer_.apply(message, palette_, rejection_render_options_, output, stats);
    if (!status.is_ok()) {
      ++invalid_rejection_support_frames_;
      RCLCPP_WARN(get_logger(), "rejection diagnostic skipped: %s", status.message().c_str());
      return false;
    }
    ++constructed_rejection_frames_;
    rejection_source_support_pixels_ += stats.source_support_pixels;
    rejection_accepted_pixels_ += stats.accepted_pixels;
    rejection_graph_pixels_ += stats.graph_rejected_pixels;
    rejection_non_dominant_pixels_ += stats.non_dominant_pixels;
    rejection_component_too_small_pixels_ += stats.component_too_small_pixels;
    rejection_legacy_pixels_ += stats.legacy_rejected_pixels;
    rejection_imputed_pixels_ += stats.imputed_pixels;
    rejection_image_publisher_->publish(
      *cv_bridge::CvImage(source_header, sensor_msgs::image_encodings::RGB8, output).toImageMsg());
    return true;
  }

  void publish_mask_overlay(const semantic_vision_msgs::msg::SemanticSurfletArray & message)
  {
    const int width = static_cast<int>(message.camera_info.width);
    const int height = static_cast<int>(message.camera_info.height);
    if (width <= 0 || height <= 0) {
      return;
    }
    ++constructed_mask_frames_;
    cv::Mat overlay(height, width, CV_8UC4, cv::Scalar(0, 0, 0, 0));
    cv::Mat confidence(
      height, width, CV_32FC1, cv::Scalar(-std::numeric_limits<float>::infinity()));
    std::vector<cv::Rect> rejected_mask_bounds;
    for (const auto & surflet : message.surflets) {
      cv::Mat support_state;
      try {
        support_state =
          cv_bridge::toCvCopy(surflet.support_state_patch, sensor_msgs::image_encodings::MONO8)
            ->image;
      } catch (const cv_bridge::Exception &) {
        continue;
      }
      if (
        surflet.roi_x < 0 || surflet.roi_y < 0 ||
        support_state.cols != static_cast<int>(surflet.roi_width) ||
        support_state.rows != static_cast<int>(surflet.roi_height) ||
        surflet.roi_x > width - support_state.cols || surflet.roi_y > height - support_state.rows) {
        continue;
      }
      const cv::Vec3b semantic = surflet.surface_area_too_small
                                   ? cv::Vec3b(255U, 0U, 255U)
                                   : palette_.class_rgb(surflet.class_id);
      if (surflet.surface_area_too_small) {
        cv::Mat detector_support;
        cv::compare(
          support_state, semantic_vision_msgs::msg::SemanticSurflet::OUTSIDE_DETECTOR_SUPPORT,
          detector_support, cv::CMP_NE);
        const cv::Rect local_bounds = cv::boundingRect(detector_support);
        if (!local_bounds.empty()) {
          rejected_mask_bounds.emplace_back(
            surflet.roi_x + local_bounds.x, surflet.roi_y + local_bounds.y, local_bounds.width,
            local_bounds.height);
        }
      }
      for (int row = 0; row < support_state.rows; ++row) {
        for (int column = 0; column < support_state.cols; ++column) {
          if (
            support_state.at<std::uint8_t>(row, column) ==
            semantic_vision_msgs::msg::SemanticSurflet::OUTSIDE_DETECTOR_SUPPORT) {
            continue;
          }
          const int source_row = surflet.roi_y + row;
          const int source_column = surflet.roi_x + column;
          float & selected = confidence.at<float>(source_row, source_column);
          if (surflet.confidence < selected) {
            continue;
          }
          selected = surflet.confidence;
          overlay.at<cv::Vec4b>(source_row, source_column) = cv::Vec4b(
            semantic[0], semantic[1], semantic[2], static_cast<std::uint8_t>(mask_overlay_alpha_));
        }
      }
    }
    for (const cv::Rect & bounds : rejected_mask_bounds) {
      cv::rectangle(overlay, bounds, cv::Scalar(255, 0, 255, 255), 1, cv::LINE_8);
    }
    mask_image_publisher_->publish(
      *cv_bridge::CvImage(message.header, "rgba8", overlay).toImageMsg());
  }

  void cleanup_stale_markers()
  {
    if (!has_input_) {
      return;
    }
    const rclcpp::Time current_time = this->now();
    const double idle_s = (current_time - last_input_time_).seconds();
    if (idle_s <= style_.marker_lifetime_s) {
      return;
    }
    std_msgs::msg::Header header;
    header.stamp = current_time;
    header.frame_id = last_frame_id_;
    const auto publish_deletes =
      [&header](
        const std::string & marker_namespace, const std::set<int> & ids,
        rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr publisher) {
        if (ids.empty() || publisher->get_subscription_count() == 0U) {
          return;
        }
        visualization_msgs::msg::MarkerArray markers;
        for (const int id : ids) {
          markers.markers.push_back(delete_marker(header, marker_namespace, id));
        }
        publisher->publish(markers);
      };
    publish_deletes("accepted_mesh", active_mesh_ids_, mesh_marker_publisher_);
    publish_deletes("accepted_mesh_coarse", active_coarse_mesh_ids_, coarse_mesh_marker_publisher_);
    publish_deletes("raw_measured_aabb", active_raw_aabb_ids_, aabb_marker_publisher_);
    publish_deletes("accepted_surface_aabb", active_accepted_aabb_ids_, aabb_marker_publisher_);
    publish_deletes("pca_obb", active_obb_ids_, obb_marker_publisher_);
    publish_deletes("arithmetic_surface_centroid", active_center_ids_, centers_marker_publisher_);
    publish_deletes("surface_geometric_median", active_center_ids_, centers_marker_publisher_);
    publish_deletes("pca_obb_center", active_center_ids_, centers_marker_publisher_);
    publish_deletes("pca_axes", active_axes_ids_, axes_marker_publisher_);
    publish_deletes("camera_rays", active_ray_ids_, ray_marker_publisher_);
    publish_deletes("labels", active_label_ids_, label_marker_publisher_);
    active_mesh_ids_.clear();
    active_coarse_mesh_ids_.clear();
    active_raw_aabb_ids_.clear();
    active_accepted_aabb_ids_.clear();
    active_obb_ids_.clear();
    active_center_ids_.clear();
    active_axes_ids_.clear();
    active_ray_ids_.clear();
    active_label_ids_.clear();
    has_input_ = false;
  }

  void log_counters(double visualization_ms)
  {
    if (processed_arrays_ % 32U != 0U) {
      return;
    }
    std::vector<double> ordered = visualization_ms_samples_;
    std::sort(ordered.begin(), ordered.end());
    const auto percentile = [&ordered](double probability) {
      if (ordered.empty()) {
        return 0.0;
      }
      const double position = probability * static_cast<double>(ordered.size() - 1U);
      const std::size_t lower = static_cast<std::size_t>(position);
      const std::size_t upper = std::min(lower + 1U, ordered.size() - 1U);
      const double fraction = position - static_cast<double>(lower);
      return ordered[lower] + fraction * (ordered[upper] - ordered[lower]);
    };
    RCLCPP_INFO(
      get_logger(),
      "viz stats received=%lu processed=%lu missing_input=%lu resets=%lu "
      "dropped=%lu queue_hwm=%zu "
      "published axes=%lu rays=%lu labels=%lu meshes=%lu aabbs=%lu "
      "obbs=%lu centers=%lu mask=%lu skipped mask=%lu meshes=%lu aabbs=%lu "
      "obbs=%lu centers=%lu axes=%lu rays=%lu labels=%lu "
      "last_ms=%.2f p95_ms=%.2f p99_ms=%.2f",
      received_arrays_, processed_arrays_, missing_source_arrays_, source_sequence_resets_,
      dropped_queue_overflow_, queue_high_water_mark_, published_axes_, published_rays_,
      published_labels_, published_meshes_, published_aabbs_, published_obbs_, published_centers_,
      published_mask_frames_, skipped_mask_no_subscriber_, skipped_meshes_no_subscriber_,
      skipped_aabbs_no_subscriber_, skipped_obbs_no_subscriber_, skipped_centers_no_subscriber_,
      skipped_axes_no_subscriber_, skipped_rays_no_subscriber_, skipped_labels_no_subscriber_,
      visualization_ms, percentile(0.95), percentile(0.99));
    RCLCPP_INFO(
      get_logger(),
      "viz construction markers axes=%lu rays=%lu labels=%lu meshes=%lu "
      "aabbs=%lu obbs=%lu centers=%lu transforms=%lu "
      "images mask=%lu rejection=%lu "
      "published rejection=%lu mask_info=%lu "
      "skipped rejection=%lu mask_info=%lu "
      "source_sub starts=%lu stops=%lu skipped=%lu dropped=%lu missing=%lu "
      "invalid_source=%lu invalid_support=%lu "
      "pixels source=%lu accepted=%lu graph=%lu non_dominant=%lu "
      "component_too_small=%lu legacy=%lu imputed=%lu",
      constructed_axes_markers_, constructed_ray_markers_, constructed_label_markers_,
      constructed_mesh_markers_, constructed_aabb_markers_, constructed_obb_markers_,
      constructed_center_markers_, constructed_transforms_, constructed_mask_frames_,
      constructed_rejection_frames_, published_rejection_frames_, published_mask_camera_info_,
      skipped_rejection_no_subscriber_, skipped_mask_camera_info_no_subscriber_,
      source_subscription_starts_, source_subscription_stops_, skipped_source_images_no_subscriber_,
      dropped_source_images_, missing_rejection_source_frames_, invalid_rejection_source_frames_,
      invalid_rejection_support_frames_, rejection_source_support_pixels_,
      rejection_accepted_pixels_, rejection_graph_pixels_, rejection_non_dominant_pixels_,
      rejection_component_too_small_pixels_, rejection_legacy_pixels_, rejection_imputed_pixels_);
  }

  void process_array(const semantic_vision_msgs::msg::SemanticSurfletArray & message)
  {
    const auto started = std::chrono::steady_clock::now();
    last_input_time_ = this->now();
    last_frame_id_ = message.header.frame_id;
    has_input_ = true;
    if (publish_debug_topics_) {
      refresh_source_image_subscription();
    }

    const bool want_mask =
      publish_debug_topics_ && mask_image_publisher_->get_subscription_count() > 0U;
    const bool want_mask_camera_info =
      publish_debug_topics_ && mask_camera_info_publisher_->get_subscription_count() > 0U;
    const bool want_rejection =
      publish_debug_topics_ && rejection_image_publisher_->get_subscription_count() > 0U;
    const bool want_full_mesh = mesh_marker_publisher_->get_subscription_count() > 0U;
    const bool want_coarse_mesh =
      publish_debug_topics_ && coarse_mesh_marker_publisher_->get_subscription_count() > 0U;
    const bool want_aabb =
      publish_debug_topics_ && aabb_marker_publisher_->get_subscription_count() > 0U;
    const bool want_obb = obb_marker_publisher_->get_subscription_count() > 0U;
    const bool want_centers = centers_marker_publisher_->get_subscription_count() > 0U;
    const bool want_axes = axes_marker_publisher_->get_subscription_count() > 0U;
    const bool want_ray =
      publish_debug_topics_ && ray_marker_publisher_->get_subscription_count() > 0U;
    const bool want_label = label_marker_publisher_->get_subscription_count() > 0U;

    const bool any_subscriber = want_mask || want_mask_camera_info || want_rejection ||
                                want_full_mesh || want_coarse_mesh || want_aabb || want_obb ||
                                want_centers || want_axes || want_ray || want_label ||
                                publish_diagnostic_tf_;
    if (!any_subscriber) {
      source_images_.clear();
      ++skipped_mask_no_subscriber_;
      ++skipped_mask_camera_info_no_subscriber_;
      ++skipped_rejection_no_subscriber_;
      ++skipped_meshes_no_subscriber_;
      ++skipped_aabbs_no_subscriber_;
      ++skipped_obbs_no_subscriber_;
      ++skipped_centers_no_subscriber_;
      return;
    }

    if (want_mask) {
      publish_mask_overlay(message);
      ++published_mask_frames_;
    } else {
      ++skipped_mask_no_subscriber_;
    }
    if (want_mask_camera_info) {
      sensor_msgs::msg::CameraInfo camera_info = message.camera_info;
      camera_info.header = message.header;
      mask_camera_info_publisher_->publish(camera_info);
      ++published_mask_camera_info_;
    } else {
      ++skipped_mask_camera_info_no_subscriber_;
    }
    if (want_rejection) {
      if (publish_rejection_overlay(message)) {
        ++published_rejection_frames_;
      }
    } else {
      source_images_.clear();
      ++skipped_rejection_no_subscriber_;
    }

    visualization_msgs::msg::MarkerArray axes_markers;
    visualization_msgs::msg::MarkerArray ray_markers;
    visualization_msgs::msg::MarkerArray label_markers;
    visualization_msgs::msg::MarkerArray mesh_markers;
    visualization_msgs::msg::MarkerArray coarse_mesh_markers;
    visualization_msgs::msg::MarkerArray aabb_markers;
    visualization_msgs::msg::MarkerArray obb_markers;
    visualization_msgs::msg::MarkerArray center_markers;
    std::set<int> current_mesh_ids;
    std::set<int> current_coarse_mesh_ids;
    std::set<int> current_raw_aabb_ids;
    std::set<int> current_accepted_aabb_ids;
    std::set<int> current_obb_ids;
    std::set<int> current_center_ids;
    std::set<int> current_axes_ids;
    std::set<int> current_ray_ids;
    std::set<int> current_label_ids;
    std::vector<geometry_msgs::msg::TransformStamped> transforms;

    if (
      want_full_mesh || want_coarse_mesh || want_aabb || want_obb || want_centers || want_axes ||
      want_ray || want_label) {
      std::vector<std::size_t> order(message.surflets.size());
      for (std::size_t index = 0U; index < order.size(); ++index) {
        order[index] = index;
      }
      std::sort(order.begin(), order.end(), [&message](std::size_t first, std::size_t second) {
        const auto & left = message.surflets[first];
        const auto & right = message.surflets[second];
        if (left.class_id != right.class_id) {
          return left.class_id < right.class_id;
        }
        const float left_y = left.bbox_xyxy[1] + left.bbox_xyxy[3];
        const float right_y = right.bbox_xyxy[1] + right.bbox_xyxy[3];
        if (left_y != right_y) {
          return left_y < right_y;
        }
        return left.bbox_xyxy[0] + left.bbox_xyxy[2] < right.bbox_xyxy[0] + right.bbox_xyxy[2];
      });
      std::map<int, int> class_counts;
      for (const std::size_t index : order) {
        const auto & surflet = message.surflets[index];
        const int marker_id = static_cast<int>(index);
        if (!surflet.geometry_valid) {
          if (want_aabb) {
            append_raw_measured_aabb(
              message, surflet, marker_id, aabb_markers, current_raw_aabb_ids);
          }
          continue;
        }
        if (surflet.surface_area_too_small) {
          if (want_aabb) {
            append_raw_measured_aabb(
              message, surflet, marker_id, aabb_markers, current_raw_aabb_ids);
            append_accepted_surface_aabb(
              message, surflet, marker_id, aabb_markers, current_accepted_aabb_ids);
          }
          continue;
        }
        if (want_full_mesh) {
          append_mesh(
            message, surflet, marker_id, "accepted_mesh", 1, mesh_markers, current_mesh_ids);
        }
        if (want_coarse_mesh) {
          append_mesh(
            message, surflet, marker_id, "accepted_mesh_coarse", mesh_grid_stride_,
            coarse_mesh_markers, current_coarse_mesh_ids);
        }
        if (want_aabb) {
          append_raw_measured_aabb(message, surflet, marker_id, aabb_markers, current_raw_aabb_ids);
          append_accepted_surface_aabb(
            message, surflet, marker_id, aabb_markers, current_accepted_aabb_ids);
        }
        if (want_obb) {
          append_obb(message, surflet, marker_id, obb_markers, current_obb_ids);
        }
        if (want_centers) {
          append_centers(message, surflet, marker_id, center_markers, current_center_ids);
        }
        if (want_axes || want_ray || want_label) {
          const int ordinal = ++class_counts[surflet.class_id];
          const std::string label = label_token(surflet.class_name) + "_" +
                                    std::to_string(ordinal) + "_" + message.stream_id;
          append_axes_ray_label_and_tf(
            message, surflet, marker_id, label, want_axes, want_ray, want_label, axes_markers,
            ray_markers, label_markers, current_axes_ids, current_ray_ids, current_label_ids,
            transforms);
        }
      }
    }

    if (!want_full_mesh && !want_coarse_mesh) {
      ++skipped_meshes_no_subscriber_;
    }
    if (!want_aabb) {
      ++skipped_aabbs_no_subscriber_;
    }
    if (!want_obb) {
      ++skipped_obbs_no_subscriber_;
    }
    if (!want_centers) {
      ++skipped_centers_no_subscriber_;
    }
    if (!want_axes) {
      ++skipped_axes_no_subscriber_;
    }
    if (!want_ray) {
      ++skipped_rays_no_subscriber_;
    }
    if (!want_label) {
      ++skipped_labels_no_subscriber_;
    }

    if (want_full_mesh) {
      append_delete_markers(
        message.header, "accepted_mesh", active_mesh_ids_, current_mesh_ids, mesh_markers);
      constructed_mesh_markers_ += mesh_markers.markers.size();
      mesh_marker_publisher_->publish(mesh_markers);
      ++published_meshes_;
      active_mesh_ids_ = std::move(current_mesh_ids);
    }
    if (want_coarse_mesh) {
      append_delete_markers(
        message.header, "accepted_mesh_coarse", active_coarse_mesh_ids_, current_coarse_mesh_ids,
        coarse_mesh_markers);
      constructed_mesh_markers_ += coarse_mesh_markers.markers.size();
      coarse_mesh_marker_publisher_->publish(coarse_mesh_markers);
      ++published_meshes_;
      active_coarse_mesh_ids_ = std::move(current_coarse_mesh_ids);
    }
    if (want_aabb) {
      append_delete_markers(
        message.header, "raw_measured_aabb", active_raw_aabb_ids_, current_raw_aabb_ids,
        aabb_markers);
      append_delete_markers(
        message.header, "accepted_surface_aabb", active_accepted_aabb_ids_,
        current_accepted_aabb_ids, aabb_markers);
      constructed_aabb_markers_ += aabb_markers.markers.size();
      aabb_marker_publisher_->publish(aabb_markers);
      ++published_aabbs_;
      active_raw_aabb_ids_ = std::move(current_raw_aabb_ids);
      active_accepted_aabb_ids_ = std::move(current_accepted_aabb_ids);
    }
    if (want_obb) {
      append_delete_markers(
        message.header, "pca_obb", active_obb_ids_, current_obb_ids, obb_markers);
      constructed_obb_markers_ += obb_markers.markers.size();
      obb_marker_publisher_->publish(obb_markers);
      ++published_obbs_;
      active_obb_ids_ = std::move(current_obb_ids);
    }
    if (want_centers) {
      append_delete_markers(
        message.header, "arithmetic_surface_centroid", active_center_ids_, current_center_ids,
        center_markers);
      append_delete_markers(
        message.header, "surface_geometric_median", active_center_ids_, current_center_ids,
        center_markers);
      append_delete_markers(
        message.header, "pca_obb_center", active_center_ids_, current_center_ids, center_markers);
      constructed_center_markers_ += center_markers.markers.size();
      centers_marker_publisher_->publish(center_markers);
      ++published_centers_;
      active_center_ids_ = std::move(current_center_ids);
    }
    if (want_axes) {
      append_delete_markers(
        message.header, "pca_axes", active_axes_ids_, current_axes_ids, axes_markers);
      constructed_axes_markers_ += axes_markers.markers.size();
      constructed_transforms_ += transforms.size();
      axes_marker_publisher_->publish(axes_markers);
      ++published_axes_;
      if (transform_broadcaster_) {
        for (const auto & transform : transforms) {
          transform_broadcaster_->sendTransform(transform);
        }
      }
      active_axes_ids_ = std::move(current_axes_ids);
    }
    if (want_ray) {
      append_delete_markers(
        message.header, "camera_rays", active_ray_ids_, current_ray_ids, ray_markers);
      constructed_ray_markers_ += ray_markers.markers.size();
      ray_marker_publisher_->publish(ray_markers);
      ++published_rays_;
      active_ray_ids_ = std::move(current_ray_ids);
    }
    if (want_label) {
      append_delete_markers(
        message.header, "labels", active_label_ids_, current_label_ids, label_markers);
      constructed_label_markers_ += label_markers.markers.size();
      label_marker_publisher_->publish(label_markers);
      ++published_labels_;
      active_label_ids_ = std::move(current_label_ids);
    }

    ++processed_arrays_;
    const double visualization_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
    last_visualization_ms_ = visualization_ms;
    visualization_ms_samples_.push_back(visualization_ms);
    if (visualization_ms_samples_.size() > 1000U) {
      visualization_ms_samples_.erase(visualization_ms_samples_.begin());
    }
    log_counters(visualization_ms);
  }

  SemanticSurfletVisualizationStyle style_;
  double mesh_marker_lifetime_s_ = 5.0;
  double obb_line_width_m_ = 0.004 / 6.0;
  int mesh_grid_stride_ = 1;
  double stale_cleanup_period_s_ = 0.25;
  std::size_t input_queue_capacity_ = 32U;
  int mask_overlay_alpha_ = 180;
  bool publish_normal_topics_ = false;
  bool publish_debug_topics_ = false;
  bool publish_diagnostic_tf_ = true;
  std::string source_image_topic_;
  StablePalette palette_;
  SemanticSurfletRejectionRenderer rejection_renderer_;
  SemanticSurfletRejectionRenderOptions rejection_render_options_;
  std::deque<semantic_vision_msgs::msg::SemanticSurfletArray::ConstSharedPtr> pending_;
  std::deque<sensor_msgs::msg::Image::ConstSharedPtr> source_images_;
  std::set<int> active_mesh_ids_;
  std::set<int> active_coarse_mesh_ids_;
  std::set<int> active_raw_aabb_ids_;
  std::set<int> active_accepted_aabb_ids_;
  std::set<int> active_obb_ids_;
  std::set<int> active_center_ids_;
  std::set<int> active_axes_ids_;
  std::set<int> active_ray_ids_;
  std::set<int> active_label_ids_;
  std::string last_frame_id_;
  rclcpp::Time last_input_time_{0, 0, RCL_ROS_TIME};
  bool has_input_ = false;
  double last_visualization_ms_ = 0.0;
  std::vector<double> visualization_ms_samples_;
  std::uint64_t received_arrays_ = 0U;
  std::uint64_t processed_arrays_ = 0U;
  std::uint64_t last_source_sequence_ = 0U;
  std::uint64_t missing_source_arrays_ = 0U;
  std::uint64_t source_sequence_resets_ = 0U;
  std::uint64_t dropped_queue_overflow_ = 0U;
  std::size_t queue_high_water_mark_ = 0U;
  std::uint64_t published_axes_ = 0U;
  std::uint64_t published_rays_ = 0U;
  std::uint64_t published_labels_ = 0U;
  std::uint64_t published_meshes_ = 0U;
  std::uint64_t published_aabbs_ = 0U;
  std::uint64_t published_obbs_ = 0U;
  std::uint64_t published_centers_ = 0U;
  std::uint64_t published_mask_frames_ = 0U;
  std::uint64_t published_mask_camera_info_ = 0U;
  std::uint64_t published_rejection_frames_ = 0U;
  std::uint64_t skipped_mask_no_subscriber_ = 0U;
  std::uint64_t skipped_mask_camera_info_no_subscriber_ = 0U;
  std::uint64_t skipped_rejection_no_subscriber_ = 0U;
  std::uint64_t skipped_source_images_no_subscriber_ = 0U;
  std::uint64_t skipped_meshes_no_subscriber_ = 0U;
  std::uint64_t skipped_aabbs_no_subscriber_ = 0U;
  std::uint64_t skipped_obbs_no_subscriber_ = 0U;
  std::uint64_t skipped_centers_no_subscriber_ = 0U;
  std::uint64_t skipped_axes_no_subscriber_ = 0U;
  std::uint64_t skipped_rays_no_subscriber_ = 0U;
  std::uint64_t skipped_labels_no_subscriber_ = 0U;
  std::uint64_t source_subscription_starts_ = 0U;
  std::uint64_t source_subscription_stops_ = 0U;
  std::uint64_t dropped_source_images_ = 0U;
  std::uint64_t missing_rejection_source_frames_ = 0U;
  std::uint64_t invalid_rejection_source_frames_ = 0U;
  std::uint64_t invalid_rejection_support_frames_ = 0U;
  std::uint64_t constructed_axes_markers_ = 0U;
  std::uint64_t constructed_ray_markers_ = 0U;
  std::uint64_t constructed_label_markers_ = 0U;
  std::uint64_t constructed_mesh_markers_ = 0U;
  std::uint64_t constructed_aabb_markers_ = 0U;
  std::uint64_t constructed_obb_markers_ = 0U;
  std::uint64_t constructed_center_markers_ = 0U;
  std::uint64_t constructed_transforms_ = 0U;
  std::uint64_t constructed_mask_frames_ = 0U;
  std::uint64_t constructed_rejection_frames_ = 0U;
  std::uint64_t rejection_source_support_pixels_ = 0U;
  std::uint64_t rejection_accepted_pixels_ = 0U;
  std::uint64_t rejection_graph_pixels_ = 0U;
  std::uint64_t rejection_non_dominant_pixels_ = 0U;
  std::uint64_t rejection_component_too_small_pixels_ = 0U;
  std::uint64_t rejection_legacy_pixels_ = 0U;
  std::uint64_t rejection_imputed_pixels_ = 0U;
  std::unique_ptr<tf2_ros::TransformBroadcaster> transform_broadcaster_;
  rclcpp::Subscription<semantic_vision_msgs::msg::SemanticSurfletArray>::SharedPtr subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr source_image_subscription_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr axes_marker_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr ray_marker_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr label_marker_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr mesh_marker_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr coarse_mesh_marker_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr aabb_marker_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr obb_marker_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr centers_marker_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr mask_image_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr mask_camera_info_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr rejection_image_publisher_;
  rclcpp::TimerBase::SharedPtr stale_cleanup_timer_;
};

}  // namespace semantic_vision

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<semantic_vision::SemanticSurfletVisualizer>());
  } catch (const std::exception & error) {
    std::cerr << "semantic_surflet_visualizer: " << error.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
