# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

# Low-rate status of a physics simulation, for viewers and monitors.

std_msgs/Header header            # stamp: current simulation time
string engine                     # physics provider name
float64 timestep                  # physics step [s]
int32 n_substeps                  # substeps per step
float64 real_time_factor          # simulated seconds per wall second, rolling window
float64 step_rate                 # physics steps per wall second [Hz]
bool paused
string[] static_bodies            # bodies fixed in place; they never move under applied forces
