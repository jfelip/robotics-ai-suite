// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_INPUT_DEPTH_IMAGE_VIEW_HPP
#define TSDF_ESDF_INPUT_DEPTH_IMAGE_VIEW_HPP

#include <cstddef>
#include <cstdint>
#include <stdexcept>

namespace tsdf_esdf
{

// Synchronous, read-only view over a 16UC1 image buffer. The owner of bytes
// must outlive all users of the view.
class ConstDepthImageView
{
public:
  ConstDepthImageView(
    const std::uint8_t * data, int width, int height, std::size_t step_bytes, float depth_scale_m,
    std::uint16_t invalid_value, bool bigendian)
  : data_(data),
    width_(width),
    height_(height),
    step_bytes_(step_bytes),
    depth_scale_m_(depth_scale_m),
    invalid_value_(invalid_value),
    bigendian_(bigendian)
  {
    if (
      data_ == 0 || width_ <= 0 || height_ <= 0 ||
      step_bytes_ < static_cast<std::size_t>(width_) * 2u || (step_bytes_ % 2u) != 0u ||
      depth_scale_m_ <= 0.0f) {
      throw std::invalid_argument("Invalid depth image view");
    }
  }

  int width() const { return width_; }
  int height() const { return height_; }
  std::size_t rowStridePixels() const { return step_bytes_ / 2u; }
  float depthScale() const { return depth_scale_m_; }
  std::uint16_t invalidValue() const { return invalid_value_; }

  std::uint16_t atOffset(std::size_t offset) const
  {
    const std::uint8_t * bytes = data_ + offset * 2u;
    std::uint16_t value = 0u;
    if (bigendian_) {
      value = static_cast<std::uint16_t>((static_cast<std::uint16_t>(bytes[0]) << 8u) | bytes[1]);
    } else {
      value = static_cast<std::uint16_t>(
        static_cast<std::uint16_t>(bytes[0]) | (static_cast<std::uint16_t>(bytes[1]) << 8u));
    }
    return value;
  }

private:
  const std::uint8_t * data_;
  int width_;
  int height_;
  std::size_t step_bytes_;
  float depth_scale_m_;
  std::uint16_t invalid_value_;
  bool bigendian_;
};

}  // namespace tsdf_esdf

#endif