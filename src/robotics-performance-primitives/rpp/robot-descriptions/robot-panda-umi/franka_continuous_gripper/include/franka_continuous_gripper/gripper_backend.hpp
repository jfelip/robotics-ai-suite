// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

namespace franka_continuous_gripper {

struct GripperBackendState {
  double width{0.0};
  double max_width{0.0};
  bool is_grasped{false};
};

class GripperBackend {
 public:
  virtual ~GripperBackend() = default;

  virtual bool homing() = 0;
  virtual bool move(double width, double speed) = 0;
  virtual bool grasp(double width,
                     double speed,
                     double force,
                     double epsilon_inner,
                     double epsilon_outer) = 0;
  virtual bool stop() = 0;
  virtual GripperBackendState readOnce() = 0;
  // Rebuild the hardware connection after a communication failure. Returns
  // true only if a fresh connection was established.
  virtual bool reconnect() { return false; }
};

}  // namespace franka_continuous_gripper