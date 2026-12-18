# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

# Pulls a point of a body link toward a world target, as a viewer mouse drag does.
# The physics engine applies a spring-damper force at the anchor on every step, until a
# command with active=false arrives or the commands stop for longer than its timeout.

std_msgs/Header header
string body                       # body name, as in SimulationState
string link                       # link name, as in SimulationState
geometry_msgs/Point anchor        # grabbed point in the link frame of SimulationLink.pose [m]
geometry_msgs/Point target        # where the anchor is pulled, world frame [m]
float64 stiffness_scale 1.0       # multiplies the engine's drag stiffness
bool active                       # false releases the drag
