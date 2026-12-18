// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_ROS_LIVE_CAPTURE_COHORT_HPP
#define TSDF_ESDF_ROS_LIVE_CAPTURE_COHORT_HPP

#include <algorithm>
#include <cstdint>
#include <map>
#include <stdexcept>
#include <string>
#include <tsdf_esdf_msgs/msg/image_payload.hpp>
#include <tsdf_esdf_ros/input_mapping.hpp>
#include <tsdf_esdf_ros/live_capture_acceptance.hpp>
#include <utility>
#include <vector>

namespace tsdf_esdf_ros
{

struct CameraImageSample
{
  std::string camera_id;
  tsdf_esdf_msgs::msg::ImagePayload image;
};

struct AcceptedCapture
{
  std::uint64_t provider_epoch = 0u;
  std::uint64_t sequence = 0u;
  std::uint64_t minimum_source_stamp_nanoseconds = 0u;
  std::uint64_t maximum_source_stamp_nanoseconds = 0u;
  std::uint64_t measured_skew_nanoseconds = 0u;
  std::vector<CameraImageSample> images;
  std::vector<tsdf_esdf_msgs::msg::CameraCalibration> calibrations;
  std::vector<TransformSample> tf_samples;
};

class FourCameraLiveCohort
{
public:
  FourCameraLiveCohort(
    const std::vector<std::string> & camera_ids, std::uint64_t max_skew_nanoseconds)
  : camera_ids_(camera_ids),
    acceptance_(camera_ids, max_skew_nanoseconds),
    pending_epoch_(0u),
    pending_sequence_(0u),
    pending_()
  {
    if (camera_ids_.empty() || camera_ids_.size() > 4u) {
      throw std::invalid_argument("camera set must contain one to four cameras");
    }
    for (const std::string & camera_id : camera_ids_) {
      if (camera_id.empty() || pending_.count(camera_id) != 0u) {
        throw std::invalid_argument("camera IDs must be unique and non-empty");
      }
      pending_[camera_id] = CameraImageSample();
    }
  }

  void setCalibration(const tsdf_esdf_msgs::msg::CameraCalibration & calibration)
  {
    acceptance_.setCalibration(calibration);
  }

  void reconnect()
  {
    acceptance_.reconnect();
    pending_epoch_ = 0u;
    pending_sequence_ = 0u;
    for (auto & entry : pending_) {
      entry.second = CameraImageSample();
    }
  }

  bool submit(
    const std::string & camera_id, tsdf_esdf_msgs::msg::ImagePayload image,
    std::uint64_t provider_epoch, std::uint64_t sequence, AcceptedCapture * accepted_capture)
  {
    if (
      pending_.find(camera_id) == pending_.end() || sequence == 0u ||
      image.source_sequence != sequence || image.source_frame_id.empty()) {
      return false;
    }
    if (
      pending_sequence_ != 0u &&
      (provider_epoch != pending_epoch_ || sequence < pending_sequence_)) {
      return false;
    }
    if (
      pending_sequence_ == 0u || sequence > pending_sequence_ || provider_epoch != pending_epoch_) {
      clearPending();
      pending_epoch_ = provider_epoch;
      pending_sequence_ = sequence;
    }
    pending_[camera_id] = CameraImageSample{camera_id, std::move(image)};

    for (const std::string & configured_id : camera_ids_) {
      if (pending_[configured_id].camera_id.empty()) {
        return false;
      }
    }

    std::vector<const tsdf_esdf_msgs::msg::ImagePayload *> image_views;
    image_views.reserve(camera_ids_.size());
    for (const std::string & configured_id : camera_ids_) {
      image_views.push_back(&pending_[configured_id].image);
    }
    if (!acceptance_.acceptView(image_views, provider_epoch, nullptr)) {
      clearPending();
      return false;
    }

    if (accepted_capture != nullptr) {
      accepted_capture->provider_epoch = provider_epoch;
      accepted_capture->sequence = sequence;
      accepted_capture->minimum_source_stamp_nanoseconds =
        tsdf_esdf_ros::timeToNanoseconds(pending_[camera_ids_.front()].image.source_stamp);
      accepted_capture->maximum_source_stamp_nanoseconds =
        accepted_capture->minimum_source_stamp_nanoseconds;
      accepted_capture->images.clear();
      accepted_capture->images.reserve(camera_ids_.size());
      accepted_capture->calibrations.clear();
      accepted_capture->calibrations.reserve(camera_ids_.size());
      for (const std::string & configured_id : camera_ids_) {
        accepted_capture->images.push_back(std::move(pending_[configured_id]));
        accepted_capture->calibrations.push_back(acceptance_.calibration(configured_id));
        const std::uint64_t stamp =
          tsdf_esdf_ros::timeToNanoseconds(pending_[configured_id].image.source_stamp);
        accepted_capture->minimum_source_stamp_nanoseconds =
          std::min(accepted_capture->minimum_source_stamp_nanoseconds, stamp);
        accepted_capture->maximum_source_stamp_nanoseconds =
          std::max(accepted_capture->maximum_source_stamp_nanoseconds, stamp);
      }
      accepted_capture->measured_skew_nanoseconds =
        accepted_capture->maximum_source_stamp_nanoseconds -
        accepted_capture->minimum_source_stamp_nanoseconds;
    }
    clearPending();
    return true;
  }

  const FourCameraCaptureAcceptance & acceptance() const { return acceptance_; }

private:
  void clearPending()
  {
    for (auto & entry : pending_) {
      entry.second = CameraImageSample();
    }
  }

  std::vector<std::string> camera_ids_;
  FourCameraCaptureAcceptance acceptance_;
  std::uint64_t pending_epoch_;
  std::uint64_t pending_sequence_;
  std::map<std::string, CameraImageSample> pending_;
};

}  // namespace tsdf_esdf_ros

#endif
