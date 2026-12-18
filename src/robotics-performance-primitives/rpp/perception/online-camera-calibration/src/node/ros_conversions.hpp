// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <Eigen/Geometry>
#include <builtin_interfaces/msg/time.hpp>
#include <cstdint>
#include <geometry_msgs/msg/transform.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <memory>
#include <opencv2/core.hpp>
#include <rpp_camera_msgs/msg/shared_memory_frame.hpp>
#include <rpp_camera_shm/shm_frame_subscriber.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>
#include <string>

#include "online_camera_calibration/apriltag_detector.hpp"
#include "online_camera_calibration/input_contract.hpp"

namespace online_camera_calibration
{

std::int64_t to_nanoseconds(const builtin_interfaces::msg::Time & stamp);

/// Copies a bgr8, rgb8, bgra8 or mono8 image into a BGR matrix; throws on bad data.
cv::Mat image_to_bgr(const sensor_msgs::msg::Image & image);

/// Base topic of the SHM streams of a camera: the image topic without a trailing
/// "/image_raw", as the SHM producers name them (<base>/shm/region, <base>/shm/frame).
std::string shm_base_topic(const std::string & image_topic);

/// Copies one SHM slot into an image whose encoding names the slot's channel order, so
/// image_to_bgr converts it like a sensor_msgs/Image. Throws on an unsupported pixel
/// format or a malformed slot.
std::shared_ptr<sensor_msgs::msg::Image> shm_frame_to_image(
  const rpp_camera_msgs::msg::SharedMemoryFrame & frame, const rpp_camera_shm::ShmFrameView & view);

ImageMetadata image_metadata(const sensor_msgs::msg::Image & image);
CameraInfoMetadata camera_info_metadata(const sensor_msgs::msg::CameraInfo & info);
CameraIntrinsics camera_intrinsics(const sensor_msgs::msg::CameraInfo & info);

Eigen::Isometry3d to_isometry(const geometry_msgs::msg::Transform & transform);

geometry_msgs::msg::TransformStamped to_transform_stamped(
  const Eigen::Isometry3d & pose, const std::string & parent, const std::string & child,
  const builtin_interfaces::msg::Time & stamp);

/// Wraps a BGR matrix in a bgr8 image message.
sensor_msgs::msg::Image to_image_message(const cv::Mat & bgr, const std_msgs::msg::Header & header);

}  // namespace online_camera_calibration
