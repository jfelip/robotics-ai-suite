// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "online_camera_calibration/apriltag_detector.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <stdexcept>
#include <utility>

#include "apriltag_families.hpp"

extern "C" {
#include "apriltag_pose.h"
}

namespace online_camera_calibration
{
namespace
{

bool finite_non_negative(double value) { return std::isfinite(value) && value >= 0.0; }

void validate_detector_config(const DetectorConfig & config)
{
  const bool valid =
    std::isfinite(config.decimate) && config.decimate > 0.0 && finite_non_negative(config.blur) &&
    config.threads > 0 && config.pose_iterations > 0 &&
    finite_non_negative(config.min_decision_margin) && finite_non_negative(config.min_span_px) &&
    finite_non_negative(config.min_pixel_area) && config.max_hamming >= 0;
  if (!valid) {
    throw std::invalid_argument("invalid AprilTag detector configuration");
  }
}

void validate_intrinsics(const CameraIntrinsics & intrinsics)
{
  const bool valid = std::isfinite(intrinsics.fx) && intrinsics.fx > 0.0 &&
                     std::isfinite(intrinsics.fy) && intrinsics.fy > 0.0 &&
                     std::isfinite(intrinsics.cx) && std::isfinite(intrinsics.cy);
  if (!valid) {
    throw std::invalid_argument("camera intrinsics must be finite with positive focal lengths");
  }
}

double corner_span_px(const apriltag_detection_t & detection)
{
  double span = 0.0;
  for (int a = 0; a < 4; ++a) {
    for (int b = a + 1; b < 4; ++b) {
      span = std::max(
        span,
        std::hypot(detection.p[a][0] - detection.p[b][0], detection.p[a][1] - detection.p[b][1]));
    }
  }
  return span;
}

TagDetection make_detection(const apriltag_detection_t & raw, double size_m)
{
  TagDetection detection;
  detection.id = raw.id;
  detection.size_m = size_m;
  detection.hamming = raw.hamming;
  detection.decision_margin = raw.decision_margin;
  detection.span_px = corner_span_px(raw);
  double twice_area = 0.0;
  for (int corner = 0; corner < 4; ++corner) {
    const int next = (corner + 1) % 4;
    twice_area += raw.p[corner][0] * raw.p[next][1] - raw.p[next][0] * raw.p[corner][1];
    detection.corners_px[corner] = {raw.p[corner][0], raw.p[corner][1]};
  }
  detection.pixel_area_px2 = std::abs(twice_area) * 0.5;
  return detection;
}

bool passes_quality(const TagDetection & detection, const DetectorConfig & config)
{
  return detection.hamming <= config.max_hamming &&
         detection.decision_margin >= config.min_decision_margin &&
         detection.span_px >= config.min_span_px &&
         detection.pixel_area_px2 >= config.min_pixel_area;
}

double reprojection_rms_px(const TagDetection & detection, const CameraIntrinsics & intrinsics)
{
  const double half = detection.size_m * 0.5;
  const std::array<Eigen::Vector3d, 4> corners{
    {{-half, half, 0.0}, {half, half, 0.0}, {half, -half, 0.0}, {-half, -half, 0.0}}};
  double squared_error = 0.0;
  for (std::size_t index = 0; index < corners.size(); ++index) {
    const Eigen::Vector3d point = detection.T_camera_tag * corners[index];
    if (!point.allFinite() || point.z() <= 0.0) {
      return std::numeric_limits<double>::infinity();
    }
    const Eigen::Vector2d projected{
      intrinsics.fx * point.x() / point.z() + intrinsics.cx,
      intrinsics.fy * point.y() / point.z() + intrinsics.cy};
    squared_error += (projected - detection.corners_px[index]).squaredNorm();
  }
  return std::sqrt(squared_error / static_cast<double>(corners.size()));
}

/// Releases the matrices of an apriltag pose.
struct PoseGuard
{
  apriltag_pose_t pose{};
  PoseGuard() = default;
  PoseGuard(const PoseGuard &) = delete;
  PoseGuard & operator=(const PoseGuard &) = delete;
  ~PoseGuard()
  {
    if (pose.R != nullptr) {
      matd_destroy(pose.R);
    }
    if (pose.t != nullptr) {
      matd_destroy(pose.t);
    }
  }
  bool finite() const
  {
    if (pose.R == nullptr || pose.t == nullptr) {
      return false;
    }
    for (int row = 0; row < 3; ++row) {
      for (int col = 0; col < 3; ++col) {
        if (!std::isfinite(MATD_EL(pose.R, row, col))) {
          return false;
        }
      }
      if (!std::isfinite(MATD_EL(pose.t, row, 0))) {
        return false;
      }
    }
    return true;
  }
  Eigen::Isometry3d isometry() const
  {
    Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
    for (int row = 0; row < 3; ++row) {
      for (int col = 0; col < 3; ++col) {
        result.matrix()(row, col) = MATD_EL(pose.R, row, col);
      }
      result.matrix()(row, 3) = MATD_EL(pose.t, row, 0);
    }
    return result;
  }
};

void estimate_pose(
  TagDetection & detection, apriltag_detection_t & raw, const CameraIntrinsics & intrinsics,
  int iterations)
{
  apriltag_detection_info_t info{};
  info.det = &raw;
  info.tagsize = detection.size_m;
  info.fx = intrinsics.fx;
  info.fy = intrinsics.fy;
  info.cx = intrinsics.cx;
  info.cy = intrinsics.cy;
  double error_one = std::numeric_limits<double>::infinity();
  double error_two = std::numeric_limits<double>::infinity();
  PoseGuard one;
  PoseGuard two;
  estimate_tag_pose_orthogonal_iteration(
    &info, &error_one, &one.pose, &error_two, &two.pose, iterations);
  const bool valid_one = one.finite() && std::isfinite(error_one);
  const bool valid_two = two.finite() && std::isfinite(error_two);
  if (!valid_one && !valid_two) {
    return;
  }
  const bool use_two = valid_two && (!valid_one || error_two < error_one);
  detection.T_camera_tag = use_two ? two.isometry() : one.isometry();
  detection.pose_valid = detection.T_camera_tag.translation().z() > 0.0;
  detection.reprojection_rms_px = reprojection_rms_px(detection, intrinsics);
}

cv::Mat to_gray(const cv::Mat & image)
{
  if (image.channels() == 1) {
    return image.isContinuous() ? image : image.clone();
  }
  cv::Mat gray;
  cv::cvtColor(image, gray, image.channels() == 3 ? cv::COLOR_BGR2GRAY : cv::COLOR_BGRA2GRAY);
  return gray;
}

void destroy_detector(apriltag_detector_t * detector)
{
  if (detector != nullptr) {
    apriltag_detector_destroy(detector);
  }
}

}  // namespace

struct AprilTagDetector::Impl
{
  // The detector references the family, so it is declared last and destroyed first.
  detail::FamilyPtr family;
  std::unique_ptr<apriltag_detector_t, void (*)(apriltag_detector_t *)> detector;

  explicit Impl(const DetectorConfig & config)
  : family(detail::create_tag_family(config.family)),
    detector(apriltag_detector_create(), destroy_detector)
  {
    if (!family) {
      throw std::invalid_argument("unsupported AprilTag family: " + config.family);
    }
    apriltag_detector_add_family(detector.get(), family.get());
    detector->quad_decimate = static_cast<float>(config.decimate);
    detector->quad_sigma = static_cast<float>(config.blur);
    detector->nthreads = config.threads;
    detector->refine_edges = config.refine_edges;
  }
};

AprilTagDetector::AprilTagDetector(
  DetectorConfig config, std::map<std::int64_t, double> tag_sizes_m)
: config_(std::move(config)), tag_sizes_m_(std::move(tag_sizes_m))
{
  validate_detector_config(config_);
  impl_ = std::make_unique<Impl>(config_);
}

AprilTagDetector::~AprilTagDetector() = default;

DetectionResult AprilTagDetector::detect(
  const cv::Mat & image, const CameraIntrinsics & intrinsics) const
{
  DetectionResult result;
  if (image.empty()) {
    return result;
  }
  validate_intrinsics(intrinsics);
  const auto start = std::chrono::steady_clock::now();
  result.processed_image = image;
  if (config_.undistort && !intrinsics.dist_coeffs.empty()) {
    const cv::Mat camera_matrix =
      (cv::Mat_<double>(3, 3) << intrinsics.fx, 0.0, intrinsics.cx, 0.0, intrinsics.fy,
       intrinsics.cy, 0.0, 0.0, 1.0);
    cv::Mat undistorted;
    cv::undistort(image, undistorted, camera_matrix, intrinsics.dist_coeffs);
    result.processed_image = undistorted;
  }
  const cv::Mat gray = to_gray(result.processed_image);
  image_u8_t frame{gray.cols, gray.rows, static_cast<int32_t>(gray.step), gray.data};
  zarray_t * detections = apriltag_detector_detect(impl_->detector.get(), &frame);
  for (int index = 0; index < zarray_size(detections); ++index) {
    apriltag_detection_t * raw = nullptr;
    zarray_get(detections, index, &raw);
    const auto size = tag_sizes_m_.find(raw->id);
    if (size == tag_sizes_m_.end()) {
      continue;
    }
    auto detection = make_detection(*raw, size->second);
    if (!passes_quality(detection, config_)) {
      continue;
    }
    estimate_pose(detection, *raw, intrinsics, config_.pose_iterations);
    result.tags.push_back(std::move(detection));
  }
  apriltag_detections_destroy(detections);
  result.runtime_ms =
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
  return result;
}

const std::vector<std::string> & supported_tag_families() { return detail::tag_family_names(); }

}  // namespace online_camera_calibration
