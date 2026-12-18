// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <Eigen/Geometry>
#include <chrono>
#include <cstdint>
#include <deque>
#include <map>
#include <mutex>
#include <opencv2/core.hpp>
#include <optional>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>
#include <string>
#include <vector>

#include "online_camera_calibration/apriltag_detector.hpp"
#include "online_camera_calibration/calibration_state.hpp"
#include "online_camera_calibration/configuration.hpp"
#include "online_camera_calibration/input_contract.hpp"
#include "online_camera_calibration/pose_fusion.hpp"

namespace online_camera_calibration
{

using SteadyTime = std::chrono::steady_clock::time_point;

enum class CameraStatus
{
  waiting_for_input,
  image_stream_stale,
  input_rejected,
  processing_error,
  no_tags,
  detecting,
  accepted,
  disabled,
};

std::string to_string(CameraStatus status);

struct CameraFrame
{
  sensor_msgs::msg::Image::ConstSharedPtr image;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr info;
};

/// Latest image and CameraInfo of a camera, shared by the subscriptions and the timer.
class CameraInput
{
public:
  void push_image(sensor_msgs::msg::Image::ConstSharedPtr image, SteadyTime arrival);
  void push_info(sensor_msgs::msg::CameraInfo::ConstSharedPtr info);
  /// Takes the pending image with the CameraInfo closest to its stamp, if both are present.
  std::optional<CameraFrame> take();
  void clear();
  double input_fps() const;
  std::optional<SteadyTime> last_arrival() const;

private:
  mutable std::mutex mutex_;
  sensor_msgs::msg::Image::ConstSharedPtr pending_image_;
  /// Recent CameraInfo messages; each image is paired with the closest stamp.
  std::deque<sensor_msgs::msg::CameraInfo::ConstSharedPtr> infos_;
  std::optional<SteadyTime> last_arrival_;
  std::int64_t last_stamp_ns_{0};
  double input_fps_{0.0};
};

/// Result of processing one frame.
struct ProcessedFrame
{
  std_msgs::msg::Header header;
  std::string encoding;
  CameraIntrinsics intrinsics;
  DetectionResult detection;
  /// Detections with a valid pose within the reprojection limit.
  std::vector<TagDetection> usable;
};

struct FrameMetrics
{
  double detector_runtime_ms{0.0};
  double processing_runtime_ms{0.0};
  double overlay_runtime_ms{0.0};
  double best_decision_margin{0.0};
  double best_reprojection_rms_px{0.0};
};

/// Detection, fusion and calibration state of one camera.
class CameraPipeline
{
public:
  CameraPipeline(const CameraConfig & camera, const CalibrationConfig & config);

  const CameraConfig & camera() const { return camera_; }
  CameraInput & input() { return input_; }
  const CameraInput & input() const { return input_; }
  CalibrationState & state() { return state_; }
  const CalibrationState & state() const { return state_; }

  CameraStatus status() const { return status_; }
  void set_status(CameraStatus status) { status_ = status; }
  const std::string & last_error() const { return last_error_; }
  void set_error(const std::string & error);
  FrameMetrics & metrics() { return metrics_; }
  const FrameMetrics & metrics() const { return metrics_; }
  const std::vector<std::int64_t> & detected_tag_ids() const { return detected_tag_ids_; }

  /// True when a frame should be processed now: always while calibrating,
  /// at the monitoring rate otherwise.
  bool due(SteadyTime now) const;
  void mark_checked(SteadyTime now);

  /// Checks the input contract and detects tags; empty when the input is rejected.
  std::optional<ProcessedFrame> process(const CameraFrame & frame, std::int64_t now_ns);

  /// Adds the usable detections to the fusion windows and refreshes the fused poses.
  void add_samples(const ProcessedFrame & frame);

  /// Fused pose of each tag window after the last update, if it has enough inliers.
  const std::map<std::int64_t, std::optional<FusedPose>> & fused() const { return fused_; }
  std::size_t sample_count(std::int64_t tag_id) const;

  /// Stable fused tags and the camera pose each implies.
  std::vector<AcceptanceCandidate> candidates(const Eigen::Isometry3d & T_link_optical) const;

  /// True when at least one fused window passes the stability gates.
  bool has_stable_fusion() const;

  /// Camera pose implied by the best usable detection of one frame.
  std::optional<Eigen::Isometry3d> estimate(
    const ProcessedFrame & frame, const Eigen::Isometry3d & T_link_optical) const;

  /// Clears the fusion windows and starts a new calibration.
  void restart_calibration();

  /// Last processed frame, used to redraw the overlay of a stale stream.
  const ProcessedFrame * last_frame() const { return last_frame_ ? &*last_frame_ : nullptr; }

private:
  void refresh_fused();
  void record_detections(const ProcessedFrame & frame);

  CameraConfig camera_;
  const CalibrationConfig & config_;
  std::map<std::int64_t, const TagConfig *> tags_;
  CameraInput input_;
  AprilTagDetector detector_;
  CameraInputContract input_contract_;
  CalibrationState state_;
  std::map<std::int64_t, PoseFusionWindow> windows_;
  std::map<std::int64_t, std::optional<FusedPose>> fused_;
  CameraStatus status_{CameraStatus::waiting_for_input};
  std::string last_error_;
  FrameMetrics metrics_;
  std::vector<std::int64_t> detected_tag_ids_;
  std::uint64_t stream_epoch_{0};
  std::optional<SteadyTime> next_check_;
  std::optional<ProcessedFrame> last_frame_;
};

}  // namespace online_camera_calibration
