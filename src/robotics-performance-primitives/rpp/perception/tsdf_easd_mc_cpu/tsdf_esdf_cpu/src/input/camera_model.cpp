// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <cmath>
#include <stdexcept>
#include <tsdf_esdf/input/camera_model.hpp>

namespace tsdf_esdf
{

CameraModel::CameraModel(
  int width, int height, float fx, float fy, float cx, float cy, const Transform & optical_to_base)
: width_(width),
  height_(height),
  fx_(fx),
  fy_(fy),
  cx_(cx),
  cy_(cy),
  optical_to_base_(optical_to_base)
{
  if (
    width <= 0 || height <= 0 || !std::isfinite(fx) || !std::isfinite(fy) || !std::isfinite(cx) ||
    !std::isfinite(cy) || !(fx > 0.0f) || !(fy > 0.0f) ||
    !optical_to_base_.isometry().matrix().allFinite()) {
    throw std::invalid_argument("Invalid camera dimensions or focal length");
  }
}

void CameraModel::validateForGrid(const std::string & grid_frame_id) const
{
  if (
    optical_frame_id_.empty() || base_frame_id_.empty() || grid_frame_id.empty() ||
    base_frame_id_ != grid_frame_id) {
    throw std::invalid_argument("camera optical/base frames must be non-empty and target the grid");
  }
}

Eigen::Vector3f CameraModel::rayDirectionOptical(float u, float v) const
{
  return Eigen::Vector3f((u - cx_) / fx_, (v - cy_) / fy_, 1.0f);
}

Eigen::Vector3f CameraModel::rayOriginBase() const
{
  return optical_to_base_.transformPoint(Eigen::Vector3f::Zero());
}

Eigen::Vector3f CameraModel::rayDirectionBase(float u, float v) const
{
  const Eigen::Vector3f direction_optical = rayDirectionOptical(u, v);
  const Eigen::Vector3f origin_base = rayOriginBase();
  return optical_to_base_.transformPoint(direction_optical) - origin_base;
}

bool CameraModel::projectBasePoint(
  const Eigen::Vector3f & point_base, Eigen::Vector2f * pixel, float * axial_depth_m) const
{
  if (pixel == NULL || axial_depth_m == NULL) {
    return false;
  }
  const Eigen::Vector3f point_optical = optical_to_base_.inverse().transformPoint(point_base);
  if (!point_optical.allFinite() || !(point_optical.z() > 0.0f)) {
    return false;
  }
  const float u = fx_ * point_optical.x() / point_optical.z() + cx_;
  const float v = fy_ * point_optical.y() / point_optical.z() + cy_;
  if (
    !std::isfinite(u) || !std::isfinite(v) || u < 0.0f || u >= static_cast<float>(width_) ||
    v < 0.0f || v >= static_cast<float>(height_) || !std::isfinite(point_optical.z())) {
    return false;
  }
  *pixel = Eigen::Vector2f(u, v);
  *axial_depth_m = point_optical.z();
  return true;
}

}  // namespace tsdf_esdf
