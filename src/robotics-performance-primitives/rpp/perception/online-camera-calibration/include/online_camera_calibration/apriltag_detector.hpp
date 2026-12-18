// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <Eigen/Geometry>
#include <array>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <opencv2/core.hpp>
#include <string>
#include <vector>

namespace online_camera_calibration
{

/// Pinhole intrinsics of the image passed to the detector.
struct CameraIntrinsics
{
  double fx{0.0};
  double fy{0.0};
  double cx{0.0};
  double cy{0.0};
  int width{0};
  int height{0};
  /// Distortion coefficients in OpenCV order; empty means no distortion.
  cv::Mat dist_coeffs;
};

/// Detection, pose estimation and quality settings of the AprilTag detector.
struct DetectorConfig
{
  std::string family{"tag36h11"};
  double decimate{1.0};
  double blur{0.0};
  int threads{2};
  bool refine_edges{true};
  int pose_iterations{50};
  double min_decision_margin{0.0};
  double min_span_px{0.0};
  double min_pixel_area{0.0};
  int max_hamming{0};
  bool undistort{true};
};

/// One configured tag seen in an image.
struct TagDetection
{
  std::int64_t id{0};
  double size_m{0.0};
  /// Tag pose in the camera optical frame.
  Eigen::Isometry3d T_camera_tag{Eigen::Isometry3d::Identity()};
  /// Corner reprojection RMS error of the estimated pose, in pixels.
  double reprojection_rms_px{std::numeric_limits<double>::infinity()};
  int hamming{0};
  double decision_margin{0.0};
  double span_px{0.0};
  double pixel_area_px2{0.0};
  std::array<Eigen::Vector2d, 4> corners_px{};
  bool pose_valid{false};
};

struct DetectionResult
{
  double runtime_ms{0.0};
  /// Image the detector worked on (undistorted when enabled).
  cv::Mat processed_image;
  std::vector<TagDetection> tags;
};

/// AprilTag detector restricted to a set of tag IDs with known sizes.
///
/// Wraps the AprilRobotics apriltag library: detection, orthogonal iteration
/// pose estimation and quality filtering. Not thread-safe.
class AprilTagDetector
{
public:
  /// Throws std::invalid_argument for an invalid configuration or family.
  AprilTagDetector(DetectorConfig config, std::map<std::int64_t, double> tag_sizes_m);
  ~AprilTagDetector();

  AprilTagDetector(const AprilTagDetector &) = delete;
  AprilTagDetector & operator=(const AprilTagDetector &) = delete;

  /// Detects the configured tags in a BGR, BGRA or mono image.
  DetectionResult detect(const cv::Mat & image, const CameraIntrinsics & intrinsics) const;

  const DetectorConfig & config() const { return config_; }

private:
  struct Impl;
  DetectorConfig config_;
  std::map<std::int64_t, double> tag_sizes_m_;
  std::unique_ptr<Impl> impl_;
};

/// AprilTag families the detector supports.
const std::vector<std::string> & supported_tag_families();

}  // namespace online_camera_calibration
