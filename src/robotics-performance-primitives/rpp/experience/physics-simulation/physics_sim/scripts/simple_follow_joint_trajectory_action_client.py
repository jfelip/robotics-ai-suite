# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""
This script is a simple action client that sends a goal to the follow_joint_trajectory action server.
The goal is to move the robot to a sequence of joint configurations to test the controller
with different time requirements.
"""

import rospy
import actionlib
from control_msgs.msg import FollowJointTrajectoryAction, FollowJointTrajectoryGoal
from trajectory_msgs.msg import JointTrajectoryPoint
from control_msgs.msg import JointTolerance
import numpy as np
import time


def main():
    rospy.init_node('simple_follow_joint_trajectory_action_client')
    joint_names = [
        "pmcb_arm_joint1",
        "pmcb_arm_joint2",
        "pmcb_arm_joint4",
        "pmcb_arm_joint5",
        "pmcb_arm_joint3",
        "pmcb_arm_joint6"
    ]

    rospy.loginfo('Waiting for the follow_joint_trajectory action server...')

    # Create an action client
    client = actionlib.SimpleActionClient(
        '/pybullet_sim/pm_buddy/arm/follow_joint_trajectory',
        FollowJointTrajectoryAction
    )
    client.wait_for_server()
    rospy.loginfo('...connected.')

    # Create a goal
    goal = FollowJointTrajectoryGoal()
    goal.trajectory.joint_names = joint_names

    # Create points
    point1 = JointTrajectoryPoint()
    point1.positions = [0, 0, 0, 0, 0, 0]
    point1.velocities = [0, 0, 0, 0, 0, 0]
    point1.time_from_start = rospy.Duration(5)

    point2 = JointTrajectoryPoint()
    point2.positions = [-np.pi/2, 0, 0, -np.pi/2, 0, 0]
    point2.velocities = [0, 0, 0, 0, 0, 0]
    point2.time_from_start = rospy.Duration(5)

    point3 = JointTrajectoryPoint()
    point3.positions = [0, 0, 0, 0, 0, 0]
    point3.velocities = [0, 0, 0, 0, 0, 0]
    point3.time_from_start = rospy.Duration(5)

    # Add points to the trajectory
    goal.trajectory.points = [point1, point2, point3]

    # Send the goal
    goal.path_tolerance = [JointTolerance(name=jname, position=0.01) for jname in joint_names]
    goal.goal_tolerance = [JointTolerance(name=jname, position=0.001) for jname in joint_names]

    goal.trajectory.header.stamp = rospy.Time.now()
    rospy.loginfo('Sending goal...')
    client.send_goal(goal)
    rospy.loginfo('Goal sent. Waiting for result...')

    # Wait for the result
    client.wait_for_result()
    print('Done')


if __name__ == '__main__':
    main()
