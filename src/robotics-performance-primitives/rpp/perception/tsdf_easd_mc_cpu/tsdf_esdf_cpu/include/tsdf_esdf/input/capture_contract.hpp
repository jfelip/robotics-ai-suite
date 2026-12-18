// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_INPUT_CAPTURE_CONTRACT_HPP
#define TSDF_ESDF_INPUT_CAPTURE_CONTRACT_HPP

#include <cstddef>
#include <cstdint>
#include <string>
#include <tsdf_esdf/geometry/grid.hpp>
#include <tsdf_esdf/input/camera_model.hpp>
#include <tsdf_esdf/input/depth_image.hpp>
#include <vector>

namespace tsdf_esdf
{

struct CaptureFrame
{
  CameraModel camera;
  DepthImage depth;
};

struct CaptureValidationPolicy
{
  std::size_t camera_count = 4u;
  // A deliberately generous default. Applications may tighten this after
  // measuring their sensors and transport path.
  std::uint64_t max_timestamp_skew_nanoseconds = 100000000ULL;
  bool require_frame_ids = true;
  bool require_matching_sequence = true;
};

struct CaptureValidationResult
{
  bool valid;
  std::string reason;
};

// A ROS-free, value-owned set of camera frames. Adapters construct this object
// after converting and validating their native messages. Processing receives a
// complete capture rather than unrelated image/calibration vectors.
class CaptureContract
{
public:
  CaptureContract(const Grid & grid, const std::vector<CaptureFrame> & frames);

  const Grid & grid() const { return grid_; }
  std::size_t size() const { return frames_.size(); }
  const CaptureFrame & frame(std::size_t index) const { return frames_[index]; }

  // The latest source timestamp is the conservative completed-capture stamp:
  // all frames are available by this time. Per-camera timestamps remain in the
  // individual DepthImage objects for TF lookup and synchronization diagnostics.
  std::uint64_t captureTimestampNanoseconds() const;

  CaptureValidationResult validate(
    const CaptureValidationPolicy & policy = CaptureValidationPolicy()) const;

private:
  Grid grid_;
  std::vector<CaptureFrame> frames_;
};

}  // namespace tsdf_esdf

#endif
