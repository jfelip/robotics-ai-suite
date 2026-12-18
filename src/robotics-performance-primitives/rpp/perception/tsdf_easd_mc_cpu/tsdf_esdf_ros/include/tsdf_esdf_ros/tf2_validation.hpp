// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_ROS_TF2_VALIDATION_HPP
#define TSDF_ESDF_ROS_TF2_VALIDATION_HPP

#include <cmath>
#include <cstdint>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <stdexcept>
#include <string>
#include <tsdf_esdf_ros/input_mapping.hpp>

namespace tsdf_esdf_ros
{

inline TransformSample mapTf2Transform(
  const geometry_msgs::msg::TransformStamped & message, const std::string & expected_parent,
  const std::string & expected_child, const builtin_interfaces::msg::Time & query,
  std::uint64_t max_age_nanoseconds, std::uint64_t sequence)
{
  if (
    !std::isfinite(message.transform.translation.x) ||
    !std::isfinite(message.transform.translation.y) ||
    !std::isfinite(message.transform.translation.z) ||
    !std::isfinite(message.transform.rotation.x) || !std::isfinite(message.transform.rotation.y) ||
    !std::isfinite(message.transform.rotation.z) || !std::isfinite(message.transform.rotation.w)) {
    throw std::invalid_argument("TF contains non-finite values");
  }
  const double norm = message.transform.rotation.x * message.transform.rotation.x +
                      message.transform.rotation.y * message.transform.rotation.y +
                      message.transform.rotation.z * message.transform.rotation.z +
                      message.transform.rotation.w * message.transform.rotation.w;
  if (norm < 1e-12) {
    throw std::invalid_argument("TF quaternion has zero norm");
  }

  Eigen::Quaternionf rotation(
    static_cast<float>(message.transform.rotation.w),
    static_cast<float>(message.transform.rotation.x),
    static_cast<float>(message.transform.rotation.y),
    static_cast<float>(message.transform.rotation.z));
  rotation.normalize();
  Eigen::Isometry3f transform = Eigen::Isometry3f::Identity();
  transform.linear() = rotation.toRotationMatrix();
  transform.translation() = Eigen::Vector3f(
    static_cast<float>(message.transform.translation.x),
    static_cast<float>(message.transform.translation.y),
    static_cast<float>(message.transform.translation.z));

  TransformSample sample;
  sample.parent_frame_id = message.header.frame_id;
  sample.child_frame_id = message.child_frame_id;
  sample.stamp = message.header.stamp;
  sample.sequence = sequence;
  sample.transform = tsdf_esdf::Transform(transform);
  validateTransformSample(sample, expected_parent, expected_child, query, max_age_nanoseconds);
  return sample;
}

}  // namespace tsdf_esdf_ros

#endif
