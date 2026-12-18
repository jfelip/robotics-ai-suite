// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <chrono>
#include <optional>

namespace franka_continuous_gripper {

class VelocityEstimator {
 public:
  explicit VelocityEstimator(double alpha) : alpha_(alpha) {}

  double update(double width, std::chrono::steady_clock::time_point stamp) {
    if (!previous_width_ || !previous_stamp_) {
      previous_width_ = width;
      previous_stamp_ = stamp;
      filtered_velocity_ = 0.0;
      return filtered_velocity_;
    }

    const double dt = std::chrono::duration<double>(stamp - *previous_stamp_).count();
    if (dt > 0.0) {
      const double raw_velocity = (width - *previous_width_) / dt;
      filtered_velocity_ = alpha_ * raw_velocity + (1.0 - alpha_) * filtered_velocity_;
    }
    previous_width_ = width;
    previous_stamp_ = stamp;
    return filtered_velocity_;
  }

 private:
  double alpha_;
  std::optional<double> previous_width_;
  std::optional<std::chrono::steady_clock::time_point> previous_stamp_;
  double filtered_velocity_{0.0};
};

}  // namespace franka_continuous_gripper