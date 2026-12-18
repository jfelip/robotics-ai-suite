// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <image_transport/image_transport.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <map>
#include <memory>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <rpp_camera_msgs/msg/shared_memory_frame.hpp>
#include <rpp_camera_shm/shm_frame_subscriber.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <string>
#include <tf2_msgs/msg/tf_message.hpp>
#include <vector>
#include <visualization_msgs/msg/marker_array.hpp>

#include "camera_pipeline.hpp"
#include "online_camera_calibration/calibration_store.hpp"
#include "online_camera_calibration/configuration.hpp"

namespace online_camera_calibration
{

/// ROS resources and output timing of one camera.
struct CameraContext
{
  std::unique_ptr<CameraPipeline> pipeline;
  /// Exactly one frame source is set: image_subscription for "image", compressed_subscription
  /// for "compressed", shm_subscriber for "shm".
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_subscription;
  image_transport::Subscriber compressed_subscription;
  std::unique_ptr<rpp_camera_shm::ShmFrameSubscriber> shm_subscriber;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_subscription;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr overlay_publisher;
  std::optional<SteadyTime> last_observation;
  std::optional<SteadyTime> last_overlay;
  double display_fps{0.0};
};

/// Online extrinsic calibration of the configured cameras against fixed AprilTags.
///
/// Each camera calibrates at processing_policy.calibration_rate_hz until a fused
/// tag pose passes the stability gates, publishes base_frame_id -> link_frame on
/// tf_policy.accepted_topic, and then checks that pose at monitoring_rate_hz. A
/// camera that drifts for monitoring_policy.drift_check_count checks in a row is
/// calibrated again.
class OnlineCalibrationNode final : public rclcpp::Node
{
public:
  explicit OnlineCalibrationNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void ensure_single_instance();
  void create_cameras();
  void restore_persisted();
  void publish_reference_markers();

  void on_timer();
  void on_image(CameraPipeline & pipeline, sensor_msgs::msg::Image::ConstSharedPtr image);
  void on_shm_frame(
    CameraPipeline & pipeline, const rpp_camera_msgs::msg::SharedMemoryFrame & frame,
    const rpp_camera_shm::ShmFrameView & view);
  void update_stream_state(CameraContext & context, SteadyTime now);
  void process_camera(CameraContext & context, SteadyTime now);
  std::optional<ProcessedFrame> process_frame(CameraPipeline & pipeline, const CameraFrame & frame);
  void calibrate(CameraPipeline & pipeline);
  void monitor(CameraPipeline & pipeline, const ProcessedFrame & frame);
  std::optional<Eigen::Isometry3d> link_from_optical(const CameraPipeline & pipeline);

  void publish_accepted(const CameraPipeline & pipeline);
  void persist(CameraPipeline & pipeline);
  void publish_observations(CameraContext & context, const ProcessedFrame & frame, SteadyTime now);
  bool overlay_due(const CameraContext & context, SteadyTime now) const;
  void publish_overlay(
    CameraContext & context, const ProcessedFrame & frame,
    const std::vector<TagDetection> & detections, SteadyTime now);
  void publish_status(SteadyTime now, bool force);
  std::string status_signature() const;

  void set_processing_enabled(bool enabled, std_srvs::srv::SetBool::Response & response);

  CalibrationConfig config_;
  std::optional<CalibrationStore> store_;
  std::vector<std::unique_ptr<CameraContext>> cameras_;
  bool processing_enabled_{true};
  std::map<std::string, geometry_msgs::msg::TransformStamped> accepted_transforms_;
  std::string last_status_signature_;
  std::optional<SteadyTime> next_status_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr observation_publisher_;
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr accepted_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_publisher_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr status_publisher_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_service_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace online_camera_calibration
