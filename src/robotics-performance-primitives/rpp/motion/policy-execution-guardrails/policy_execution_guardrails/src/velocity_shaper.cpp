// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "policy_execution_guardrails/velocity_shaper.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

namespace policy_execution_guardrails {

VelocityShaper::VelocityShaper(VelocityShaperLimits limits)
    : limits_(validated(std::move(limits))),
      ruckig_(limits_.max_velocity.size(), limits_.control_period),
      input_(limits_.max_velocity.size()),
      output_(limits_.max_velocity.size()) {
  input_.control_interface = ruckig::ControlInterface::Velocity;
  input_.synchronization = ruckig::Synchronization::None;
  std::copy(limits_.max_velocity.begin(), limits_.max_velocity.end(),
            input_.max_velocity.begin());
  std::copy(limits_.max_acceleration.begin(), limits_.max_acceleration.end(),
            input_.max_acceleration.begin());
  std::copy(limits_.max_jerk.begin(), limits_.max_jerk.end(),
            input_.max_jerk.begin());
  reset();
}

void VelocityShaper::reset() {
  std::fill(input_.current_position.begin(), input_.current_position.end(),
            0.0);
  std::fill(input_.current_velocity.begin(), input_.current_velocity.end(),
            0.0);
  std::fill(input_.current_acceleration.begin(),
            input_.current_acceleration.end(), 0.0);
  std::fill(input_.target_velocity.begin(), input_.target_velocity.end(), 0.0);
  std::fill(input_.target_acceleration.begin(),
            input_.target_acceleration.end(), 0.0);
  output_ = ruckig::OutputParameter<ruckig::DynamicDOFs>(size());
  ruckig_.reset();
}

void VelocityShaper::set_target(const std::vector<double> &target_velocity) {
  if (target_velocity.size() != size()) {
    throw std::invalid_argument(
        "Target velocity length must match configured joints");
  }
  for (std::size_t index = 0; index < size(); ++index) {
    if (!std::isfinite(target_velocity[index])) {
      throw std::invalid_argument(
          "Target velocity must contain only finite values");
    }
    input_.target_velocity[index] =
        std::clamp(target_velocity[index], -limits_.max_velocity[index],
                   limits_.max_velocity[index]);
    input_.target_acceleration[index] = 0.0;
  }
}

void VelocityShaper::request_stop() {
  std::fill(input_.target_velocity.begin(), input_.target_velocity.end(), 0.0);
  std::fill(input_.target_acceleration.begin(),
            input_.target_acceleration.end(), 0.0);
}

bool VelocityShaper::update(std::vector<double> &command_velocity) {
  if (command_velocity.size() != size()) {
    return false;
  }
  const auto result = ruckig_.update(input_, output_);
  if (result < 0) {
    return false;
  }
  for (std::size_t index = 0; index < size(); ++index) {
    output_.new_velocity[index] =
        std::clamp(output_.new_velocity[index], -limits_.max_velocity[index],
                   limits_.max_velocity[index]);
  }
  output_.pass_to_input(input_);
  std::copy(output_.new_velocity.begin(), output_.new_velocity.end(),
            command_velocity.begin());
  return true;
}

bool VelocityShaper::is_stopped(double velocity_tolerance,
                                double acceleration_tolerance) const {
  if (velocity_tolerance < 0.0 || acceleration_tolerance < 0.0) {
    throw std::invalid_argument("Stop tolerances must be non-negative");
  }
  for (std::size_t index = 0; index < size(); ++index) {
    if (std::abs(input_.current_velocity[index]) > velocity_tolerance ||
        std::abs(input_.current_acceleration[index]) > acceleration_tolerance) {
      return false;
    }
  }
  return true;
}

const std::vector<double> &VelocityShaper::velocity() const {
  return input_.current_velocity;
}

const std::vector<double> &VelocityShaper::acceleration() const {
  return input_.current_acceleration;
}

std::size_t VelocityShaper::size() const { return limits_.max_velocity.size(); }

VelocityShaperLimits VelocityShaper::validated(VelocityShaperLimits limits) {
  const auto size = limits.max_velocity.size();
  if (size == 0 || limits.max_acceleration.size() != size ||
      limits.max_jerk.size() != size) {
    throw std::invalid_argument(
        "Velocity, acceleration, and jerk limits must have equal lengths");
  }
  if (!std::isfinite(limits.control_period) || limits.control_period <= 0.0) {
    throw std::invalid_argument("Control period must be finite and positive");
  }
  for (std::size_t index = 0; index < size; ++index) {
    if (!std::isfinite(limits.max_velocity[index]) ||
        limits.max_velocity[index] <= 0.0 ||
        !std::isfinite(limits.max_acceleration[index]) ||
        limits.max_acceleration[index] <= 0.0 ||
        !std::isfinite(limits.max_jerk[index]) ||
        limits.max_jerk[index] <= 0.0) {
      throw std::invalid_argument("All velocity, acceleration, and jerk limits "
                                  "must be finite and positive");
    }
  }
  return limits;
}

} // namespace policy_execution_guardrails