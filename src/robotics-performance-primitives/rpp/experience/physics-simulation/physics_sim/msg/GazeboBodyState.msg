# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

string name
geometry_msgs/Pose base_pose
geometry_msgs/Twist base_twist
float64 mass
sensor_msgs/JointState joint_state
physics_sim/GazeboLinkState[] links
