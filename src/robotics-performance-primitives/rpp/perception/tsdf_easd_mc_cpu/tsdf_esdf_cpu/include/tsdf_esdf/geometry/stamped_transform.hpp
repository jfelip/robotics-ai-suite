// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_GEOMETRY_STAMPED_TRANSFORM_HPP
#define TSDF_ESDF_GEOMETRY_STAMPED_TRANSFORM_HPP

#include <cstdint>
#include <stdexcept>
#include <string>
#include <tsdf_esdf/geometry/transform.hpp>

namespace tsdf_esdf
{

// Middleware-neutral transform identity. The transform direction is always
// source -> target, and the timestamp belongs to the source clock domain.
class StampedTransform
{
public:
  StampedTransform(
    const Transform & transform, const std::string & source_frame, const std::string & target_frame,
    std::uint64_t timestamp_nanoseconds)
  : transform_(transform),
    source_frame_(source_frame),
    target_frame_(target_frame),
    timestamp_nanoseconds_(timestamp_nanoseconds)
  {
    if (source_frame.empty() || target_frame.empty()) {
      throw std::invalid_argument("stamped transform frame IDs must not be empty");
    }
  }

  const Transform & transform() const { return transform_; }
  const std::string & sourceFrame() const { return source_frame_; }
  const std::string & targetFrame() const { return target_frame_; }
  std::uint64_t timestampNanoseconds() const { return timestamp_nanoseconds_; }

private:
  Transform transform_;
  std::string source_frame_;
  std::string target_frame_;
  std::uint64_t timestamp_nanoseconds_;
};

}  // namespace tsdf_esdf

#endif