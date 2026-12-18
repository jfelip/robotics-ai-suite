// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstddef>
#include <vector>

#include <ruckig/ruckig.hpp>

namespace policy_execution_guardrails {

struct VelocityShaperLimits {
  std::vector<double> max_velocity;
  std::vector<double> max_acceleration;
  std::vector<double> max_jerk;
  double control_period{0.0};
};

class VelocityShaper {
public:
  explicit VelocityShaper(VelocityShaperLimits limits);

  void reset();
  void set_target(const std::vector<double> &target_velocity);
  void request_stop();
  // command_velocity must already have size() elements; it is not resized.
  bool update(std::vector<double> &command_velocity);

  [[nodiscard]] bool is_stopped(double velocity_tolerance,
                                double acceleration_tolerance) const;
  [[nodiscard]] const std::vector<double> &velocity() const;
  [[nodiscard]] const std::vector<double> &acceleration() const;
  [[nodiscard]] std::size_t size() const;

private:
  static VelocityShaperLimits validated(VelocityShaperLimits limits);

  VelocityShaperLimits limits_;
  ruckig::Ruckig<ruckig::DynamicDOFs> ruckig_;
  ruckig::InputParameter<ruckig::DynamicDOFs> input_;
  ruckig::OutputParameter<ruckig::DynamicDOFs> output_;
};

} // namespace policy_execution_guardrails