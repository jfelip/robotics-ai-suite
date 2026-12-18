// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "online_camera_calibration/pose_fusion.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <vector>

namespace online_camera_calibration
{
namespace
{

Eigen::Quaterniond pose_rotation(const Eigen::Isometry3d & pose)
{
  return Eigen::Quaterniond(pose.linear()).normalized();
}

double rotation_distance(const Eigen::Quaterniond & reference, const Eigen::Quaterniond & sample)
{
  const auto normalized_reference = reference.normalized();
  auto normalized_sample = sample.normalized();
  if (normalized_reference.dot(normalized_sample) < 0.0) normalized_sample.coeffs() *= -1.0;
  return Eigen::AngleAxisd(normalized_reference.conjugate() * normalized_sample).angle();
}

double percentile(std::vector<double> values, const double fraction)
{
  if (values.empty()) return 0.0;
  std::sort(values.begin(), values.end());
  const auto index =
    std::min(values.size() - 1, static_cast<std::size_t>(std::ceil(fraction * values.size())) - 1);
  return values[index];
}

FusedPose fit(const std::deque<PoseSample> & samples, const std::vector<std::size_t> & indices)
{
  FusedPose result;
  result.sample_count = samples.size();
  result.inlier_count = indices.size();
  Eigen::Vector3d translation = Eigen::Vector3d::Zero();
  Eigen::Quaterniond reference = pose_rotation(samples[indices.front()].pose);
  Eigen::Vector4d quaternion_sum = Eigen::Vector4d::Zero();
  for (const auto index : indices) {
    translation += samples[index].pose.translation();
    Eigen::Quaterniond quaternion = pose_rotation(samples[index].pose);
    if (reference.dot(quaternion) < 0.0) quaternion.coeffs() *= -1.0;
    quaternion_sum += quaternion.coeffs();
    result.reprojection_rms_px += samples[index].reprojection_rms_px;
  }
  translation /= static_cast<double>(indices.size());
  Eigen::Quaterniond rotation(quaternion_sum);
  rotation.normalize();
  result.pose = Eigen::Isometry3d::Identity();
  result.pose.translation() = translation;
  result.pose.linear() = rotation.toRotationMatrix();
  result.reprojection_rms_px /= static_cast<double>(indices.size());
  std::vector<double> translation_deviations;
  std::vector<double> rotation_deviations;
  translation_deviations.reserve(indices.size());
  rotation_deviations.reserve(indices.size());
  for (const auto index : indices) {
    const double translation_deviation = (samples[index].pose.translation() - translation).norm();
    const double rotation_deviation =
      rotation_distance(rotation, pose_rotation(samples[index].pose));
    translation_deviations.push_back(translation_deviation);
    rotation_deviations.push_back(rotation_deviation);
    result.translation_spread_m = std::max(result.translation_spread_m, translation_deviation);
    result.rotation_spread_rad = std::max(result.rotation_spread_rad, rotation_deviation);
  }
  result.translation_mean_deviation_m =
    std::accumulate(translation_deviations.begin(), translation_deviations.end(), 0.0) /
    static_cast<double>(translation_deviations.size());
  result.rotation_mean_deviation_rad =
    std::accumulate(rotation_deviations.begin(), rotation_deviations.end(), 0.0) /
    static_cast<double>(rotation_deviations.size());
  result.translation_p95_deviation_m = percentile(translation_deviations, 0.95);
  result.translation_p99_deviation_m = percentile(translation_deviations, 0.99);
  result.rotation_p95_deviation_rad = percentile(rotation_deviations, 0.95);
  result.rotation_p99_deviation_rad = percentile(rotation_deviations, 0.99);
  return result;
}

}  // namespace

PoseFusionWindow::PoseFusionWindow(const std::size_t capacity, const std::int64_t duration_ns)
: capacity_(capacity), duration_ns_(duration_ns)
{
  if (capacity_ == 0 || duration_ns_ <= 0)
    throw std::invalid_argument("fusion window bounds must be positive");
}

void PoseFusionWindow::clear() { samples_.clear(); }

void PoseFusionWindow::expire(const std::int64_t now_timestamp_ns)
{
  if (now_timestamp_ns <= 0) return;
  while (!samples_.empty() && now_timestamp_ns - samples_.front().timestamp_ns > duration_ns_) {
    samples_.pop_front();
  }
}

void PoseFusionWindow::add(PoseSample sample)
{
  if (!sample.pose.matrix().allFinite() || sample.timestamp_ns <= 0) return;
  samples_.push_back(std::move(sample));
  while (samples_.size() > capacity_) samples_.pop_front();
  expire(samples_.back().timestamp_ns);
}

std::optional<FusedPose> PoseFusionWindow::fuse(
  const std::size_t minimum_inliers, const double outlier_percentile) const
{
  if (samples_.size() < minimum_inliers || outlier_percentile <= 0.0 || outlier_percentile > 1.0) {
    return std::nullopt;
  }
  std::vector<std::size_t> all(samples_.size());
  std::iota(all.begin(), all.end(), 0);
  const auto first = fit(samples_, all);
  std::vector<double> residuals;
  residuals.reserve(all.size());
  for (const auto index : all) {
    residuals.push_back(
      (samples_[index].pose.translation() - first.pose.translation()).norm() +
      rotation_distance(pose_rotation(first.pose), pose_rotation(samples_[index].pose)));
  }
  auto sorted = residuals;
  std::sort(sorted.begin(), sorted.end());
  const auto gate_index =
    std::min(sorted.size() - 1, static_cast<std::size_t>(outlier_percentile * sorted.size()));
  const double gate = sorted[gate_index];
  std::vector<std::size_t> inliers;
  for (std::size_t index = 0; index < residuals.size(); ++index) {
    if (residuals[index] <= gate) inliers.push_back(index);
  }
  if (inliers.size() < minimum_inliers) return std::nullopt;
  return fit(samples_, inliers);
}

}  // namespace online_camera_calibration