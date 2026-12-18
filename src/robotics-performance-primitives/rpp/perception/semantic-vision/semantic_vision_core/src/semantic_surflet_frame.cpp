// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_core/semantic_surflet_frame.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace semantic_vision
{
namespace
{

bool finite_point(const cv::Vec3d & point)
{
  return std::isfinite(point[0]) && std::isfinite(point[1]) && std::isfinite(point[2]);
}

cv::Vec3d normalized(const cv::Vec3d & value)
{
  const double magnitude = cv::norm(value);
  if (magnitude <= 1.0e-12) {
    return cv::Vec3d(0.0, 0.0, 0.0);
  }
  return value * (1.0 / magnitude);
}

double unit_score(const double numerator, const double denominator)
{
  if (denominator <= 0.0) {
    return 0.0;
  }
  return std::max(0.0, std::min(1.0, numerator / denominator));
}

Status accumulate_point_moments(
  const std::vector<cv::Vec3d> & points, const std::vector<double> * weights,
  SurfletPointMoments & output)
{
  output = SurfletPointMoments();
  if (points.empty() || (weights != nullptr && weights->size() != points.size())) {
    return Status::error(StatusCode::kInvalidArgument, "surflet point moments input is invalid");
  }

  for (std::size_t index = 0U; index < points.size(); ++index) {
    const cv::Vec3d & point = points[index];
    const double weight = weights == nullptr ? 1.0 : (*weights)[index];
    if (!finite_point(point) || !std::isfinite(weight) || weight < 0.0) {
      return Status::error(StatusCode::kInvalidArgument, "surflet point moment sample is invalid");
    }
    output.center += point * weight;
    output.total_weight += weight;
  }
  if (!std::isfinite(output.total_weight) || output.total_weight <= 0.0) {
    output = SurfletPointMoments();
    return Status::error(StatusCode::kInvalidArgument, "surflet point moment weight is zero");
  }
  output.center *= 1.0 / output.total_weight;

  for (std::size_t index = 0U; index < points.size(); ++index) {
    const double weight = weights == nullptr ? 1.0 : (*weights)[index];
    if (weight == 0.0) {
      continue;
    }
    const cv::Vec3d delta = points[index] - output.center;
    output.covariance += weight * cv::Matx33d(
                                    delta[0] * delta[0], delta[0] * delta[1], delta[0] * delta[2],
                                    delta[1] * delta[0], delta[1] * delta[1], delta[1] * delta[2],
                                    delta[2] * delta[0], delta[2] * delta[1], delta[2] * delta[2]);
  }
  output.covariance *= 1.0 / output.total_weight;
  return Status::ok();
}

}  // namespace

Status accumulate_unweighted_point_moments(
  const std::vector<cv::Vec3d> & points, SurfletPointMoments & output)
{
  return accumulate_point_moments(points, nullptr, output);
}

Status accumulate_weighted_point_moments(
  const std::vector<cv::Vec3d> & points, const std::vector<double> & weights,
  SurfletPointMoments & output)
{
  return accumulate_point_moments(points, &weights, output);
}

Status SemanticSurfletFrameConfig::validate() const
{
  if (
    !std::isfinite(eigenvalue_denominator_epsilon) ||
    !std::isfinite(normal_observability_threshold) ||
    !std::isfinite(tangent_observability_threshold) ||
    !std::isfinite(weak_camera_facing_dot_threshold) ||
    !std::isfinite(tangent_reference_minimum_norm) || eigenvalue_denominator_epsilon <= 0.0 ||
    normal_observability_threshold < 0.0 || normal_observability_threshold > 1.0 ||
    tangent_observability_threshold < 0.0 || tangent_observability_threshold > 1.0 ||
    weak_camera_facing_dot_threshold < 0.0 || weak_camera_facing_dot_threshold > 1.0 ||
    tangent_reference_minimum_norm < 0.0 || tangent_reference_minimum_norm > 1.0) {
    return Status::error(
      StatusCode::kInvalidArgument, "semantic surflet frame configuration is invalid");
  }
  return Status::ok();
}

Status estimate_semantic_surflet_frame(
  const std::vector<cv::Vec3d> & points, const SurfletPointMoments & moments,
  const cv::Vec3d & camera_position, const SemanticSurfletFrameConfig & config,
  SemanticSurfletFrame & output)
{
  output = SemanticSurfletFrame();
  const Status config_status = config.validate();
  if (
    !config_status.is_ok() || points.empty() || !finite_point(moments.center) ||
    !std::isfinite(moments.total_weight) || moments.total_weight <= 0.0 ||
    !finite_point(camera_position)) {
    return Status::error(StatusCode::kInvalidArgument, "semantic surflet frame input is invalid");
  }

  cv::Mat eigenvalues;
  cv::Mat eigenvectors;
  if (!cv::eigen(cv::Mat(moments.covariance), eigenvalues, eigenvectors)) {
    return Status::error(StatusCode::kInternalError, "semantic surflet eigendecomposition failed");
  }
  output.eigenvalues = cv::Vec3d(
    eigenvalues.at<double>(0, 0), eigenvalues.at<double>(1, 0), eigenvalues.at<double>(2, 0));

  const double denominator =
    output.eigenvalues[0] > config.eigenvalue_denominator_epsilon ? output.eigenvalues[0] : 0.0;
  output.tangent_observability_score =
    unit_score(output.eigenvalues[0] - output.eigenvalues[1], denominator);
  output.normal_observability_score =
    unit_score(output.eigenvalues[1] - output.eigenvalues[2], denominator);
  output.normal_observable =
    output.normal_observability_score >= config.normal_observability_threshold;
  output.tangent_observable = output.normal_observable && output.tangent_observability_score >=
                                                            config.tangent_observability_threshold;
  output.normal_axis_source =
    output.normal_observable ? SurfletAxisSource::kMeasured : SurfletAxisSource::kCameraCanonical;
  output.tangent_axis_source =
    output.tangent_observable ? SurfletAxisSource::kMeasured : SurfletAxisSource::kCameraCanonical;

  cv::Vec3d third = normalized(cv::Vec3d(
    eigenvectors.at<double>(2, 0), eigenvectors.at<double>(2, 1), eigenvectors.at<double>(2, 2)));
  const cv::Vec3d toward_camera = camera_position - moments.center;
  if (third.dot(toward_camera) < 0.0) {
    third = -third;
  }
  const cv::Vec3d view_direction = normalized(toward_camera);
  output.camera_facing_normal_sign_observable =
    output.normal_observable &&
    std::abs(third.dot(view_direction)) >= config.weak_camera_facing_dot_threshold;

  cv::Vec3d tangent_reference =
    cv::Vec3d(1.0, 0.0, 0.0) - third * third.dot(cv::Vec3d(1.0, 0.0, 0.0));
  if (cv::norm(tangent_reference) < config.tangent_reference_minimum_norm) {
    tangent_reference = cv::Vec3d(0.0, 1.0, 0.0) - third * third.dot(cv::Vec3d(0.0, 1.0, 0.0));
  }
  tangent_reference = normalized(tangent_reference);

  cv::Vec3d first;
  if (output.tangent_observability_score < config.tangent_observability_threshold) {
    first = tangent_reference;
  } else {
    first = normalized(cv::Vec3d(
      eigenvectors.at<double>(0, 0), eigenvectors.at<double>(0, 1), eigenvectors.at<double>(0, 2)));
    if (first.dot(tangent_reference) < 0.0) {
      first = -first;
    }
  }
  cv::Vec3d second = normalized(third.cross(first));
  first = normalized(second.cross(third));
  output.axes = cv::Matx33d(
    first[0], second[0], third[0], first[1], second[1], third[1], first[2], second[2], third[2]);

  cv::Vec3d minimum(
    std::numeric_limits<double>::max(), std::numeric_limits<double>::max(),
    std::numeric_limits<double>::max());
  cv::Vec3d maximum(
    std::numeric_limits<double>::lowest(), std::numeric_limits<double>::lowest(),
    std::numeric_limits<double>::lowest());
  for (const cv::Vec3d & point : points) {
    if (!finite_point(point)) {
      return Status::error(
        StatusCode::kInvalidArgument, "semantic surflet frame point is not finite");
    }
    const cv::Vec3d projection(first.dot(point), second.dot(point), third.dot(point));
    for (int axis = 0; axis < 3; ++axis) {
      minimum[axis] = std::min(minimum[axis], projection[axis]);
      maximum[axis] = std::max(maximum[axis], projection[axis]);
    }
  }
  output.obb_size = maximum - minimum;
  const cv::Vec3d center_projection = 0.5 * (minimum + maximum);
  output.obb_center =
    first * center_projection[0] + second * center_projection[1] + third * center_projection[2];
  return Status::ok();
}

}  // namespace semantic_vision
