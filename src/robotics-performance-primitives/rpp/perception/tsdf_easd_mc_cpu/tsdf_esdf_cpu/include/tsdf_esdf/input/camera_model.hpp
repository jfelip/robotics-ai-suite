// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_INPUT_CAMERA_MODEL_HPP
#define TSDF_ESDF_INPUT_CAMERA_MODEL_HPP

#include <Eigen/Core>
#include <string>
#include <tsdf_esdf/geometry/transform.hpp>

namespace tsdf_esdf
{

class CameraModel
{
public:
  // The Wave 1 model is pinhole and distortion-free. Distortion coefficients
  // and model conversion belong to the future CameraInfo/RealSense adapters.
  CameraModel(
    int width, int height, float fx, float fy, float cx, float cy,
    const Transform & optical_to_base);

  int width() const { return width_; }
  int height() const { return height_; }
  float fx() const { return fx_; }
  float fy() const { return fy_; }
  float cx() const { return cx_; }
  float cy() const { return cy_; }
  const Transform & opticalToBase() const { return optical_to_base_; }
  void setOpticalFrameId(const std::string & frame_id) { optical_frame_id_ = frame_id; }
  const std::string & opticalFrameId() const { return optical_frame_id_; }
  void setBaseFrameId(const std::string & frame_id) { base_frame_id_ = frame_id; }
  const std::string & baseFrameId() const { return base_frame_id_; }
  void validateForGrid(const std::string & grid_frame_id) const;

  Eigen::Vector3f rayDirectionOptical(float u, float v) const;
  Eigen::Vector3f rayOriginBase() const;
  Eigen::Vector3f rayDirectionBase(float u, float v) const;
  bool projectBasePoint(
    const Eigen::Vector3f & point_base, Eigen::Vector2f * pixel, float * axial_depth_m) const;

private:
  int width_;
  int height_;
  float fx_;
  float fy_;
  float cx_;
  float cy_;
  Transform optical_to_base_;
  std::string optical_frame_id_;
  std::string base_frame_id_;
};

}  // namespace tsdf_esdf

#endif
