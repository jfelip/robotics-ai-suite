# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

# Control modes used by active_mode.
uint8 STOPPED=0
uint8 POSITION=1
uint8 VELOCITY=2
uint8 EFFORT=3

builtin_interfaces/Time stamp

# Total jaw opening width [m].
float64 position

# Filtered finite-difference estimate of total-width velocity [m/s].
# This is not a directly measured actuator velocity.
float64 velocity

# Last positive Franka grasp-force command dispatched to grasp() [N].
# This is not measured force or motor torque. It is zero during move() and stop().
float64 commanded_effort

# Maximum total jaw opening reported by the Franka Hand [m].
float64 max_width
bool is_grasped
uint8 active_mode

# True while a libfranka motion, grasp, or homing primitive is active.
bool moving