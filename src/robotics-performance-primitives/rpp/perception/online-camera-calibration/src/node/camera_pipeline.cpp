// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "camera_pipeline.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <utility>

#include "online_camera_calibration/transform_math.hpp"
#include "ros_conversions.hpp"

namespace online_camera_calibration
{
namespace
{

DetectorConfig detector_config(const CalibrationConfig & config)
{
  const auto & apriltag = config.apriltag_policy;
  DetectorConfig detector;
  detector.family = apriltag.family;
  detector.decimate = apriltag.decimate;
  detector.blur = apriltag.blur;
  detector.threads = apriltag.threads;
  detector.refine_edges = apriltag.refine_edges;
  detector.pose_iterations = apriltag.pose_iterations;
  detector.min_span_px = apriltag.minimum_span_px;
  detector.max_hamming = apriltag.max_hamming;
  detector.undistort = apriltag.undistort;
  detector.min_decision_margin = config.quality_policy.minimum_decision_margin;
  detector.min_pixel_area = config.quality_policy.minimum_pixel_area;
  return detector;
}

std::map<std::int64_t, double> tag_sizes(const std::vector<TagConfig> & tags)
{
  std::map<std::int64_t, double> sizes;
  for (const auto & tag : tags) {
    sizes.emplace(tag.id, tag.size_m);
  }
  return sizes;
}

double smoothed(double previous, double sample)
{
  return previous == 0.0 ? sample : 0.8 * previous + 0.2 * sample;
}

}  // namespace

std::string to_string(CameraStatus status)
{
  static const std::array<std::pair<CameraStatus, const char *>, 8> names{{
    {CameraStatus::waiting_for_input, "WAITING_FOR_INPUT"},
    {CameraStatus::image_stream_stale, "IMAGE_STREAM_STALE"},
    {CameraStatus::input_rejected, "INPUT_REJECTED"},
    {CameraStatus::processing_error, "PROCESSING_ERROR"},
    {CameraStatus::no_tags, "NO_TAGS"},
    {CameraStatus::detecting, "DETECTING"},
    {CameraStatus::accepted, "ACCEPTED"},
    {CameraStatus::disabled, "DISABLED"},
  }};
  const auto entry = std::find_if(
    names.begin(), names.end(), [status](const auto & item) { return item.first == status; });
  return entry == names.end() ? "UNKNOWN" : entry->second;
}

void CameraInput::push_image(sensor_msgs::msg::Image::ConstSharedPtr image, SteadyTime arrival)
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto stamp_ns = to_nanoseconds(image->header.stamp);
  if (last_arrival_) {
    const auto stamp_interval_ns = stamp_ns - last_stamp_ns_;
    const double arrival_interval_s =
      std::chrono::duration<double>(arrival - *last_arrival_).count();
    if (stamp_interval_ns > 0) {
      input_fps_ = smoothed(input_fps_, 1.0e9 / static_cast<double>(stamp_interval_ns));
    } else if (arrival_interval_s > 0.0) {
      input_fps_ = smoothed(input_fps_, 1.0 / arrival_interval_s);
    }
  }
  last_stamp_ns_ = stamp_ns;
  last_arrival_ = arrival;
  pending_image_ = std::move(image);
}

void CameraInput::push_info(sensor_msgs::msg::CameraInfo::ConstSharedPtr info)
{
  constexpr std::size_t kKeptInfos = 10;
  std::lock_guard<std::mutex> lock(mutex_);
  infos_.push_back(std::move(info));
  if (infos_.size() > kKeptInfos) {
    infos_.pop_front();
  }
}

std::optional<CameraFrame> CameraInput::take()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!pending_image_ || infos_.empty()) {
    return std::nullopt;
  }
  const auto image_ns = to_nanoseconds(pending_image_->header.stamp);
  const auto info = std::min_element(
    infos_.begin(), infos_.end(), [image_ns](const auto & left, const auto & right) {
      return std::llabs(to_nanoseconds(left->header.stamp) - image_ns) <
             std::llabs(to_nanoseconds(right->header.stamp) - image_ns);
    });
  CameraFrame frame{std::move(pending_image_), *info};
  pending_image_.reset();
  return frame;
}

void CameraInput::clear()
{
  std::lock_guard<std::mutex> lock(mutex_);
  pending_image_.reset();
}

double CameraInput::input_fps() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return input_fps_;
}

std::optional<SteadyTime> CameraInput::last_arrival() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return last_arrival_;
}

CameraPipeline::CameraPipeline(const CameraConfig & camera, const CalibrationConfig & config)
: camera_(camera),
  config_(config),
  detector_(detector_config(config), tag_sizes(config.tags)),
  input_contract_(camera),
  state_(config.monitoring_policy)
{
  for (const auto & tag : config.tags) {
    tags_.emplace(tag.id, &tag);
    windows_.emplace(
      tag.id, PoseFusionWindow(
                config.fusion_policy.window_capacity, config.fusion_policy.window_duration_ns));
    fused_.emplace(tag.id, std::nullopt);
  }
}

void CameraPipeline::set_error(const std::string & error) { last_error_ = error; }

bool CameraPipeline::due(SteadyTime now) const
{
  return state_.mode() == CalibrationMode::calibrating || !next_check_ || now >= *next_check_;
}

void CameraPipeline::mark_checked(SteadyTime now)
{
  if (state_.mode() == CalibrationMode::calibrating) {
    next_check_.reset();
    return;
  }
  const auto period =
    std::chrono::duration<double>(1.0 / config_.processing_policy.monitoring_rate_hz);
  next_check_ = now + std::chrono::duration_cast<std::chrono::steady_clock::duration>(period);
}

std::optional<ProcessedFrame> CameraPipeline::process(
  const CameraFrame & frame, std::int64_t now_ns)
{
  const auto start = std::chrono::steady_clock::now();
  const auto check =
    input_contract_.check(image_metadata(*frame.image), camera_info_metadata(*frame.info), now_ns);
  if (!check.accepted) {
    status_ = CameraStatus::input_rejected;
    last_error_ = "input rejected: " + to_string(check.reason);
    return std::nullopt;
  }
  if (check.stream_epoch != stream_epoch_) {
    // A camera geometry change invalidates the collected samples.
    stream_epoch_ = check.stream_epoch;
    restart_calibration();
  }
  ProcessedFrame result;
  result.header = frame.image->header;
  result.encoding = frame.image->encoding;
  result.intrinsics = camera_intrinsics(*frame.info);
  result.detection = detector_.detect(image_to_bgr(*frame.image), result.intrinsics);
  for (const auto & tag : result.detection.tags) {
    if (
      tag.pose_valid &&
      tag.reprojection_rms_px <= config_.quality_policy.maximum_reprojection_rms_px) {
      result.usable.push_back(tag);
    }
  }
  record_detections(result);
  metrics_.processing_runtime_ms =
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
  last_frame_ = result;
  return result;
}

void CameraPipeline::record_detections(const ProcessedFrame & frame)
{
  const auto & tags = frame.detection.tags;
  metrics_.detector_runtime_ms = frame.detection.runtime_ms;
  metrics_.best_decision_margin = 0.0;
  metrics_.best_reprojection_rms_px = 0.0;
  detected_tag_ids_.clear();
  for (const auto & tag : tags) {
    detected_tag_ids_.push_back(tag.id);
    metrics_.best_decision_margin = std::max(metrics_.best_decision_margin, tag.decision_margin);
    const double best = metrics_.best_reprojection_rms_px;
    if (std::isfinite(tag.reprojection_rms_px) && (best == 0.0 || tag.reprojection_rms_px < best)) {
      metrics_.best_reprojection_rms_px = tag.reprojection_rms_px;
    }
  }
  if (state_.accepted()) {
    status_ = CameraStatus::accepted;
  } else {
    status_ = tags.empty() ? CameraStatus::no_tags : CameraStatus::detecting;
  }
}

void CameraPipeline::add_samples(const ProcessedFrame & frame)
{
  const auto stamp_ns = to_nanoseconds(frame.header.stamp);
  for (auto & [id, window] : windows_) {
    window.expire(stamp_ns);
  }
  for (const auto & tag : frame.usable) {
    windows_.at(tag.id).add({tag.T_camera_tag, tag.reprojection_rms_px, stamp_ns});
  }
  refresh_fused();
}

void CameraPipeline::refresh_fused()
{
  const auto & fusion = config_.fusion_policy;
  for (auto & [id, window] : windows_) {
    fused_[id] = window.fuse(fusion.minimum_inliers, fusion.outlier_percentile);
  }
}

std::size_t CameraPipeline::sample_count(std::int64_t tag_id) const
{
  return windows_.at(tag_id).size();
}

bool CameraPipeline::has_stable_fusion() const
{
  return std::any_of(fused_.begin(), fused_.end(), [this](const auto & entry) {
    return entry.second && is_stable(*entry.second, config_.stability_policy);
  });
}

std::vector<AcceptanceCandidate> CameraPipeline::candidates(
  const Eigen::Isometry3d & T_link_optical) const
{
  std::vector<AcceptanceCandidate> result;
  for (const auto & [id, fused] : fused_) {
    if (fused && is_stable(*fused, config_.stability_policy)) {
      result.push_back(
        {id, *fused,
         compose_base_camera_link(tags_.at(id)->pose_in_base, fused->pose, T_link_optical)});
    }
  }
  return result;
}

std::optional<Eigen::Isometry3d> CameraPipeline::estimate(
  const ProcessedFrame & frame, const Eigen::Isometry3d & T_link_optical) const
{
  const auto best = std::min_element(
    frame.usable.begin(), frame.usable.end(), [](const auto & left, const auto & right) {
      return left.reprojection_rms_px < right.reprojection_rms_px;
    });
  if (best == frame.usable.end()) {
    return std::nullopt;
  }
  return compose_base_camera_link(
    tags_.at(best->id)->pose_in_base, best->T_camera_tag, T_link_optical);
}

void CameraPipeline::restart_calibration()
{
  state_.restart();
  for (auto & [id, window] : windows_) {
    window.clear();
    fused_[id].reset();
  }
}

}  // namespace online_camera_calibration
