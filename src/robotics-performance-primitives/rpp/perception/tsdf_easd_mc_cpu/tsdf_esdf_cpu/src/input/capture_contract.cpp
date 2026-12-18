// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <cmath>
#include <exception>
#include <limits>
#include <set>
#include <sstream>
#include <tsdf_esdf/input/capture_contract.hpp>

namespace tsdf_esdf
{
namespace
{

CaptureValidationResult invalid(const std::string & reason)
{
  CaptureValidationResult result = {false, reason};
  return result;
}

CaptureValidationResult valid()
{
  CaptureValidationResult result = {true, std::string()};
  return result;
}

}  // namespace

CaptureContract::CaptureContract(const Grid & grid, const std::vector<CaptureFrame> & frames)
: grid_(grid), frames_(frames)
{
}

CaptureValidationResult CaptureContract::validate(const CaptureValidationPolicy & policy) const
{
  if (policy.camera_count == 0u) {
    return invalid("capture policy requires at least one camera");
  }
  if (frames_.size() != policy.camera_count) {
    std::ostringstream stream;
    stream << "capture has " << frames_.size() << " cameras; expected " << policy.camera_count;
    return invalid(stream.str());
  }
  if (policy.max_timestamp_skew_nanoseconds == 0u) {
    return invalid("timestamp skew tolerance must be non-zero");
  }

  std::uint64_t minimum_timestamp = std::numeric_limits<std::uint64_t>::max();
  std::uint64_t maximum_timestamp = 0u;
  std::uint64_t reference_sequence = 0u;
  bool have_sequence = false;
  bool have_zero_sequence = false;
  std::set<std::string> optical_frames;
  for (std::size_t index = 0u; index < frames_.size(); ++index) {
    const CaptureFrame & capture_frame = frames_[index];
    const CameraModel & camera = capture_frame.camera;
    const DepthImage & depth = capture_frame.depth;
    if (camera.width() != depth.width() || camera.height() != depth.height()) {
      return invalid("camera and depth image dimensions do not match");
    }
    if (!std::isfinite(depth.depthScale()) || depth.depthScale() <= 0.0f) {
      return invalid("depth scale must be finite and positive");
    }
    if (depth.rowStridePixels() < static_cast<std::size_t>(depth.width())) {
      return invalid("depth row stride is smaller than image width");
    }
    try {
      camera.validateForGrid(grid_.frameId());
    } catch (const std::exception & error) {
      return invalid(error.what());
    }
    if (
      policy.require_frame_ids && (camera.opticalFrameId().empty() ||
                                   camera.baseFrameId().empty() || depth.frameId().empty())) {
      return invalid("camera and depth frame IDs are required");
    }
    if (camera.opticalFrameId() != depth.frameId()) {
      return invalid("depth frame ID must equal camera optical frame ID");
    }
    if (
      !camera.opticalFrameId().empty() && !optical_frames.insert(camera.opticalFrameId()).second) {
      return invalid("capture contains duplicate camera optical frame IDs");
    }

    const std::uint64_t timestamp = depth.timestampNanoseconds();
    minimum_timestamp = std::min(minimum_timestamp, timestamp);
    maximum_timestamp = std::max(maximum_timestamp, timestamp);
    if (policy.require_matching_sequence && depth.sequence() != 0u) {
      if (!have_sequence) {
        reference_sequence = depth.sequence();
        have_sequence = true;
      } else if (depth.sequence() != reference_sequence) {
        return invalid("camera sequence numbers do not match");
      }
    } else if (policy.require_matching_sequence) {
      have_zero_sequence = true;
    }
  }

  if (policy.require_matching_sequence && have_sequence && have_zero_sequence) {
    return invalid("camera sequence numbers are incomplete");
  }
  if (maximum_timestamp - minimum_timestamp > policy.max_timestamp_skew_nanoseconds) {
    return invalid("camera timestamps exceed configured skew tolerance");
  }
  return valid();
}

std::uint64_t CaptureContract::captureTimestampNanoseconds() const
{
  std::uint64_t timestamp = 0u;
  for (const CaptureFrame & capture_frame : frames_) {
    timestamp = std::max(timestamp, capture_frame.depth.timestampNanoseconds());
  }
  return timestamp;
}

}  // namespace tsdf_esdf
