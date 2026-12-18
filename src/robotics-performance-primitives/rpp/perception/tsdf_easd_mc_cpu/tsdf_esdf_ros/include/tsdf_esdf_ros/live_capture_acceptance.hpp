// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_ROS_LIVE_CAPTURE_ACCEPTANCE_HPP
#define TSDF_ESDF_ROS_LIVE_CAPTURE_ACCEPTANCE_HPP

#include <cstdint>
#include <map>
#include <stdexcept>
#include <string>
#include <tsdf_esdf_msgs/msg/camera_calibration.hpp>
#include <tsdf_esdf_msgs/msg/image_payload.hpp>
#include <tsdf_esdf_ros/input_mapping.hpp>
#include <vector>

namespace tsdf_esdf_ros
{

struct CaptureEpoch
{
  std::uint64_t provider_epoch;
  std::uint64_t last_sequence;
  CaptureEpoch() : provider_epoch(1u), last_sequence(0u) {}
};

class FourCameraCaptureAcceptance
{
public:
  FourCameraCaptureAcceptance(
    const std::vector<std::string> & camera_ids, std::uint64_t max_skew_nanoseconds)
  : camera_ids_(camera_ids),
    max_skew_nanoseconds_(max_skew_nanoseconds),
    epoch_(),
    calibrations_(),
    calibration_generation_(0u),
    accepted_count_(0u),
    rejected_count_(0u),
    last_rejection_()
  {
    if (camera_ids_.empty() || camera_ids_.size() > 4u) {
      throw std::invalid_argument("camera set must contain one to four cameras");
    }
  }

  void setCalibration(const tsdf_esdf_msgs::msg::CameraCalibration & calibration)
  {
    if (calibration.camera_id.empty() || calibration.calibration_version == 0u) {
      throw std::invalid_argument("calibration identity is incomplete");
    }
    calibrations_[calibration.camera_id] = calibration;
    calibration_generation_ = calibration.calibration_version;
  }

  void reconnect()
  {
    ++epoch_.provider_epoch;
    epoch_.last_sequence = 0u;
  }

  bool accept(
    const std::vector<tsdf_esdf_msgs::msg::ImagePayload> & images, std::uint64_t provider_epoch,
    std::uint64_t * capture_sequence)
  {
    try {
      if (provider_epoch != epoch_.provider_epoch) {
        throw std::invalid_argument("image belongs to an old stream epoch");
      }
      const std::uint64_t sequence =
        validateCaptureGroup(images, camera_ids_, max_skew_nanoseconds_);
      if (sequence <= epoch_.last_sequence) {
        throw std::invalid_argument("capture sequence is not increasing");
      }
      if (calibrations_.size() != camera_ids_.size()) {
        throw std::invalid_argument("capture calibration set is incomplete");
      }
      for (std::size_t i = 0u; i < camera_ids_.size(); ++i) {
        if (
          calibrations_.find(camera_ids_[i]) == calibrations_.end() ||
          calibrations_[camera_ids_[i]].width != images[i].width ||
          calibrations_[camera_ids_[i]].height != images[i].height) {
          throw std::invalid_argument("capture image/calibration mismatch");
        }
        mapDepthImageView(images[i], 0.001f);
      }
      epoch_.last_sequence = sequence;
      if (capture_sequence != 0) *capture_sequence = sequence;
      ++accepted_count_;
      return true;
    } catch (const std::exception & error) {
      last_rejection_ = error.what();
      ++rejected_count_;
      return false;
    }
  }

  bool acceptView(
    const std::vector<const tsdf_esdf_msgs::msg::ImagePayload *> & images,
    std::uint64_t provider_epoch, std::uint64_t * capture_sequence)
  {
    try {
      if (provider_epoch != epoch_.provider_epoch) {
        throw std::invalid_argument("image belongs to an old stream epoch");
      }
      const std::uint64_t sequence =
        validateCaptureGroupView(images, camera_ids_, max_skew_nanoseconds_);
      if (sequence <= epoch_.last_sequence) {
        throw std::invalid_argument("capture sequence is not increasing");
      }
      if (calibrations_.size() != camera_ids_.size()) {
        throw std::invalid_argument("capture calibration set is incomplete");
      }
      for (std::size_t i = 0u; i < camera_ids_.size(); ++i) {
        const auto * image = images[i];
        const auto calibration = calibrations_.find(camera_ids_[i]);
        if (
          calibration == calibrations_.end() || calibration->second.width != image->width ||
          calibration->second.height != image->height) {
          throw std::invalid_argument("capture image/calibration mismatch");
        }
        mapDepthImageView(*image, 0.001f);
      }
      epoch_.last_sequence = sequence;
      if (capture_sequence != 0) *capture_sequence = sequence;
      ++accepted_count_;
      return true;
    } catch (const std::exception & error) {
      last_rejection_ = error.what();
      ++rejected_count_;
      return false;
    }
  }

  const CaptureEpoch & epoch() const { return epoch_; }
  const tsdf_esdf_msgs::msg::CameraCalibration & calibration(const std::string & camera_id) const
  {
    const auto iterator = calibrations_.find(camera_id);
    if (iterator == calibrations_.end()) {
      throw std::out_of_range("calibration is not available for camera");
    }
    return iterator->second;
  }
  std::uint64_t acceptedCount() const { return accepted_count_; }
  std::uint64_t rejectedCount() const { return rejected_count_; }
  const std::string & lastRejection() const { return last_rejection_; }

private:
  std::vector<std::string> camera_ids_;
  std::uint64_t max_skew_nanoseconds_;
  CaptureEpoch epoch_;
  std::map<std::string, tsdf_esdf_msgs::msg::CameraCalibration> calibrations_;
  std::uint64_t calibration_generation_;
  std::uint64_t accepted_count_;
  std::uint64_t rejected_count_;
  std::string last_rejection_;
};

}  // namespace tsdf_esdf_ros

#endif
