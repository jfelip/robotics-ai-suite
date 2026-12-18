// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_INPUT_DEPTH_IMAGE_HPP
#define TSDF_ESDF_INPUT_DEPTH_IMAGE_HPP

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace tsdf_esdf
{

class DepthImage
{
public:
  // A zero row stride selects dense packing equal to width; otherwise the
  // stride is explicit and measured in uint16_t pixels, matching a sensor row
  // step.
  DepthImage(
    int width, int height, float depth_scale_m, std::size_t row_stride_pixels = 0,
    std::uint16_t invalid_value = 0);

  int width() const { return width_; }
  int height() const { return height_; }
  std::size_t rowStridePixels() const { return row_stride_pixels_; }
  float depthScale() const { return depth_scale_m_; }
  std::uint16_t invalidValue() const { return invalid_value_; }
  std::size_t size() const { return data_.size(); }

  std::uint16_t at(int u, int v) const;
  void set(int u, int v, std::uint16_t raw_depth);
  bool valid(int u, int v) const;
  float depthMeters(int u, int v) const;
  const std::uint16_t * data() const { return data_.data(); }
  std::uint16_t * data() { return data_.data(); }
  std::uint16_t atOffset(std::size_t offset) const { return data_[offset]; }

  void setFrameId(const std::string & frame_id) { frame_id_ = frame_id; }
  const std::string & frameId() const { return frame_id_; }
  void setSequence(std::uint64_t sequence) { sequence_ = sequence; }
  std::uint64_t sequence() const { return sequence_; }
  void setTimestampNanoseconds(std::uint64_t timestamp_ns) { timestamp_ns_ = timestamp_ns; }
  std::uint64_t timestampNanoseconds() const { return timestamp_ns_; }

private:
  std::size_t offset(int u, int v) const;

  int width_;
  int height_;
  std::size_t row_stride_pixels_;
  float depth_scale_m_;
  std::uint16_t invalid_value_;
  std::vector<std::uint16_t> data_;
  std::string frame_id_;
  std::uint64_t sequence_;
  std::uint64_t timestamp_ns_;
};

}  // namespace tsdf_esdf

#endif
