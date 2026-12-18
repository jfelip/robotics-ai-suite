// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <regex>
#include <stdexcept>
#include <string>

namespace rpp_camera_capture {

constexpr int kMaxFrameDimension = 4096;
constexpr int kMaxFrameRateFps = 120;
constexpr double kMillimetresPerMetre = 1000.0;
constexpr double kScaleUnitTolerance = 1e-6;
constexpr double kMaxDepthMillimetres = 65535.0;

struct UsbProfile {
  int width;
  int height;
  int fps;
};

inline UsbProfile parse_usb_profile(const std::string & text) {
  std::smatch match;
  if (!std::regex_match(
          text, match,
          std::regex("([1-9][0-9]*)x([1-9][0-9]*)x([1-9][0-9]*)"))) {
    throw std::invalid_argument(
        "Invalid USB profile: " + text + " (expected WIDTHxHEIGHTxFPS)");
  }
  UsbProfile result{std::stoi(match[1]), std::stoi(match[2]),
                    std::stoi(match[3])};
  if (result.width > kMaxFrameDimension || result.height > kMaxFrameDimension ||
      result.fps > kMaxFrameRateFps) {
    throw std::invalid_argument("USB profile exceeds supported bounds: " +
                                text);
  }
  return result;
}

inline void copy_usb_rows(void * destination, const void * source,
                          uint32_t width_bytes, uint32_t height,
                          uint32_t source_stride, size_t source_size) {
  if (!destination || !source || source_stride < width_bytes ||
      static_cast<uint64_t>(source_stride) * height > source_size) {
    throw std::invalid_argument("Malformed USB frame geometry");
  }
  for (uint32_t row = 0; row < height; ++row) {
    std::memcpy(static_cast<uint8_t *>(destination) +
                    row * static_cast<size_t>(width_bytes),
                static_cast<const uint8_t *>(source) +
                    row * static_cast<size_t>(source_stride),
                width_bytes);
  }
}

inline void depth_to_millimetres(uint16_t * data, size_t count,
                                 double metres_per_unit) {
  if (!std::isfinite(metres_per_unit) || metres_per_unit <= 0.0) {
    throw std::invalid_argument("Invalid RealSense depth scale");
  }
  const double scale = metres_per_unit * kMillimetresPerMetre;
  if (std::abs(scale - 1.0) < kScaleUnitTolerance) {
    return;
  }
  for (size_t index = 0; index < count; ++index) {
    const double value = std::round(data[index] * scale);
    // Out-of-range values are unknown, not a false nearby surface.
    data[index] =
        value > kMaxDepthMillimetres ? 0 : static_cast<uint16_t>(value);
  }
}

}  // namespace rpp_camera_capture
