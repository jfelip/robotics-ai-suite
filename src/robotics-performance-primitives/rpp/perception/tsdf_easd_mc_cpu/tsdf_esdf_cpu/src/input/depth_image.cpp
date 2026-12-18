// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <cmath>
#include <limits>
#include <stdexcept>
#include <tsdf_esdf/input/depth_image.hpp>

namespace tsdf_esdf
{

DepthImage::DepthImage(
  int width, int height, float depth_scale_m, std::size_t row_stride_pixels,
  std::uint16_t invalid_value)
: width_(width),
  height_(height),
  row_stride_pixels_(row_stride_pixels == 0 ? static_cast<std::size_t>(width) : row_stride_pixels),
  depth_scale_m_(depth_scale_m),
  invalid_value_(invalid_value),
  data_(),
  frame_id_(),
  sequence_(0),
  timestamp_ns_(0)
{
  if (
    width <= 0 || height <= 0 || row_stride_pixels_ < static_cast<std::size_t>(width) ||
    !std::isfinite(depth_scale_m) || !(depth_scale_m > 0.0f) ||
    row_stride_pixels_ >
      std::numeric_limits<std::size_t>::max() / static_cast<std::size_t>(height)) {
    throw std::invalid_argument("Invalid depth image dimensions, stride, or scale");
  }
  data_.assign(row_stride_pixels_ * static_cast<std::size_t>(height_), invalid_value_);
}

std::size_t DepthImage::offset(int u, int v) const
{
  if (u < 0 || u >= width_ || v < 0 || v >= height_) {
    throw std::out_of_range("Depth pixel is outside the image");
  }
  return static_cast<std::size_t>(v) * row_stride_pixels_ + static_cast<std::size_t>(u);
}

std::uint16_t DepthImage::at(int u, int v) const { return data_[offset(u, v)]; }

void DepthImage::set(int u, int v, std::uint16_t raw_depth) { data_[offset(u, v)] = raw_depth; }

bool DepthImage::valid(int u, int v) const { return at(u, v) != invalid_value_; }

float DepthImage::depthMeters(int u, int v) const
{
  return static_cast<float>(at(u, v)) * depth_scale_m_;
}

}  // namespace tsdf_esdf
