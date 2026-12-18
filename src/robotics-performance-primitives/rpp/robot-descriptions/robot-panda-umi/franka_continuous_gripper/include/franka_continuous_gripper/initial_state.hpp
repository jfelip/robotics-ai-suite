// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cmath>
#include <stdexcept>

#include "franka_continuous_gripper/gripper_backend.hpp"

namespace franka_continuous_gripper {

inline GripperBackendState readInitialGripperState(GripperBackend &backend,
                                                   bool home_on_start) {
  auto state = backend.readOnce();
  if (state.max_width == 0.0) {
    if (!home_on_start) {
      throw std::runtime_error(
          "Franka Hand is not homed; startup motion is disabled. "
          "Explicitly authorize maintenance homing with home_on_start:=true, "
          "then restart with home_on_start:=false");
    }
    if (!backend.homing()) {
      throw std::runtime_error(
          "Explicitly authorized Franka Hand homing failed");
    }
    state = backend.readOnce();
  }
  if (!std::isfinite(state.max_width) || state.max_width <= 0.0 ||
      !std::isfinite(state.width) || state.width < 0.0 ||
      state.width > state.max_width) {
    throw std::runtime_error(
        "Franka Hand reported invalid initial jaw geometry");
  }
  return state;
}

} // namespace franka_continuous_gripper
