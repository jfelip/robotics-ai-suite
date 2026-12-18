// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_core/multiview_obb_contact.h"

#include <cmath>

namespace semantic_vision
{
namespace
{

cv::Matx33d quaternion_rotation(const cv::Vec4d & input)
{
  const double norm = cv::norm(input);
  const cv::Vec4d quaternion =
    norm > 0.0 && std::isfinite(norm) ? input * (1.0 / norm) : cv::Vec4d(0.0, 0.0, 0.0, 1.0);
  const double x = quaternion[0];
  const double y = quaternion[1];
  const double z = quaternion[2];
  const double w = quaternion[3];
  return cv::Matx33d(
    1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w),
    2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w),
    2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y));
}

}  // namespace

bool oriented_boxes_intersect_sat(const OrientedBox3d & first, const OrientedBox3d & second)
{
  const cv::Matx33d first_rotation = quaternion_rotation(first.pose.orientation);
  const cv::Matx33d second_rotation = quaternion_rotation(second.pose.orientation);
  const cv::Vec3d first_half = 0.5 * first.size;
  const cv::Vec3d second_half = 0.5 * second.size;

  double rotation[3][3];
  double absolute_rotation[3][3];
  constexpr double numerical_epsilon = 1e-12;
  for (int first_axis = 0; first_axis < 3; ++first_axis) {
    for (int second_axis = 0; second_axis < 3; ++second_axis) {
      rotation[first_axis][second_axis] =
        first_rotation(0, first_axis) * second_rotation(0, second_axis) +
        first_rotation(1, first_axis) * second_rotation(1, second_axis) +
        first_rotation(2, first_axis) * second_rotation(2, second_axis);
      absolute_rotation[first_axis][second_axis] =
        std::abs(rotation[first_axis][second_axis]) + numerical_epsilon;
    }
  }

  const cv::Vec3d center_delta = second.pose.position - first.pose.position;
  const cv::Vec3d translation(
    center_delta.dot(cv::Vec3d(first_rotation(0, 0), first_rotation(1, 0), first_rotation(2, 0))),
    center_delta.dot(cv::Vec3d(first_rotation(0, 1), first_rotation(1, 1), first_rotation(2, 1))),
    center_delta.dot(cv::Vec3d(first_rotation(0, 2), first_rotation(1, 2), first_rotation(2, 2))));

  for (int axis = 0; axis < 3; ++axis) {
    const double second_radius = second_half[0] * absolute_rotation[axis][0] +
                                 second_half[1] * absolute_rotation[axis][1] +
                                 second_half[2] * absolute_rotation[axis][2];
    if (std::abs(translation[axis]) > first_half[axis] + second_radius) {
      return false;
    }
  }

  for (int axis = 0; axis < 3; ++axis) {
    const double projected_translation = std::abs(
      translation[0] * rotation[0][axis] + translation[1] * rotation[1][axis] +
      translation[2] * rotation[2][axis]);
    const double first_radius = first_half[0] * absolute_rotation[0][axis] +
                                first_half[1] * absolute_rotation[1][axis] +
                                first_half[2] * absolute_rotation[2][axis];
    if (projected_translation > first_radius + second_half[axis]) {
      return false;
    }
  }

  for (int first_axis = 0; first_axis < 3; ++first_axis) {
    const int first_next = (first_axis + 1) % 3;
    const int first_last = (first_axis + 2) % 3;
    for (int second_axis = 0; second_axis < 3; ++second_axis) {
      const int second_next = (second_axis + 1) % 3;
      const int second_last = (second_axis + 2) % 3;
      const double projected_translation = std::abs(
        translation[first_last] * rotation[first_next][second_axis] -
        translation[first_next] * rotation[first_last][second_axis]);
      const double first_radius =
        first_half[first_next] * absolute_rotation[first_last][second_axis] +
        first_half[first_last] * absolute_rotation[first_next][second_axis];
      const double second_radius =
        second_half[second_next] * absolute_rotation[first_axis][second_last] +
        second_half[second_last] * absolute_rotation[first_axis][second_next];
      if (projected_translation > first_radius + second_radius) {
        return false;
      }
    }
  }
  return true;
}

}  // namespace semantic_vision
