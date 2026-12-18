#!/usr/bin/env python3
# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""
This is a controller that can be used to follow a joint trajectory. It is inspired on the JointTrajectoryController
from the ros_control package. Implements the same input and output interfaces as the JointTrajectoryController,
but controls the joints using the joint velocity interface through a ros topic. It is useful for controlling
simulations that do not provide ros control interfaces.
"""

import numpy as np
import rclpy
from control_msgs.msg import FollowJointTrajectory, FollowJointTrajectoryResult
from control_msgs.msg import FollowJointTrajectoryActionGoal
from control_msgs.msg import FollowJointTrajectoryFeedback
from control_msgs.msg import FollowJointTrajectoryActionResult
from trajectory_msgs.msg import JointTrajectoryPoint
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from actionlib import ActionServer
from actionlib_msgs.msg import GoalStatus
from pybullet_ros.pybullet_controller import CPIDController


class FollowJointTrajectoryController:
    def __init__(self,
                 joint_names,
                 joint_state_topic,
                 joint_topic,
                 trajectory_topic):
        """
        :param joint_names: (list) List of joint names to be controlled
        :param joint_state_topic: (str) ROS topic where the joint states are published
        :param joint_topic: (str) ROS topic where the joint states are published
        :param trajectory_topic: (str) ROS topic where the joint trajectory is published
        """
        self.ctrl_rate = rospy.Rate(250)
        self.pid = CPIDController(Kp=5.0, Ki=0.001, Kd=1.0, iClamp=0.1)
        self.joint_names = joint_names
        self.joint_state_topic = joint_state_topic
        self.joint_topic = joint_topic
        self.trajectory_topic = trajectory_topic
        self.joint_state = None
        self.joint_cmd_pub = rospy.Publisher(joint_topic, Float64MultiArray, queue_size=10)
        self.joint_sub = rospy.Subscriber(joint_state_topic, JointState, self.joint_callback)
        self.traj_action_server = ActionServer(trajectory_topic,
                                               FollowJointTrajectoryAction,
                                               goal_cb=self.trajectory_callback,
                                               cancel_cb=self.cancel_callback,
                                               auto_start=False)
        self.is_preempted = False

        # Wait for the joint state to be received. Print a warning after 10 seconds
        rospy.loginfo(f'Waiting for joint states at: {self.joint_state_topic}')
        for _ in range(50):
            if self.joint_state is not None:
                break
            rospy.sleep(0.1)
        if self.joint_state is None:
            rospy.logwarn(f'Joint state not received at {self.joint_state_topic}. '
                          f'Make sure the topic is being published.')

        rospy.loginfo(f'Joint names: {self.joint_names}')
        rospy.loginfo(f'Joint state received at: {self.joint_state_topic}')
        rospy.loginfo(f'Publishing joint commands to: {self.joint_topic}')
        rospy.loginfo(f'Listening to trajectory action requests at: {self.trajectory_topic}')

    def joint_callback(self, msg: JointState):
        """
        Callback function for the joint state subscriber
        :param msg: (JointState) The joint state message
        """
        # Copy the joint state message of the joints that are controlled
        if self.joint_state is None:
            self.joint_state = JointState()
            self.joint_state.name = self.joint_names
            self.joint_state.position = np.zeros(len(self.joint_names))
            self.joint_state.velocity = np.zeros(len(self.joint_names))
            self.joint_state.effort = np.zeros(len(self.joint_names))
            # Compute the joint name mappings from the received message to the controlled joints
            try:
                self.joint_state2names_map = [msg.name.index(joint) for joint in self.joint_names]
            except ValueError as e:
                rospy.logerr('Some of the controlled joints are not in the received joint state message')
                rospy.logerr(f'Controlled joints: {self.joint_names}')
                rospy.logerr(f'Received joints: {msg.name}')
                rospy.signal_shutdown('Invalid joint state message')
            rospy.loginfo(f"Joint name mapping computed: {self.joint_state2names_map}")
            self.names_map2joint_state = [self.joint_state2names_map.index(i) for i in range(len(self.joint_names))]

        self.joint_state.header = msg.header
        for i, idx in enumerate(self.joint_state2names_map):
            self.joint_state.position[i] = msg.position[idx]
            self.joint_state.velocity[i] = msg.velocity[idx]
            self.joint_state.effort[i] = msg.effort[idx]

    def cancel_callback(self, goal):
        """
        Callback function for the trajectory cancel
        :param goal: (FollowJointTrajectoryActionGoal) The goal message
        """
        rospy.loginfo('Trajectory cancelled')
        self.is_preempted = True

    def trajectory_callback(self, msg: FollowJointTrajectoryActionGoal):
        """
        Callback function for the trajectory subscriber
        :param msg: (FollowJointTrajectoryActionGoal) The trajectory message
        """
        msg = msg.goal
        self.is_preempted = False
        self.pid.reset()
        rospy.loginfo('Trajectory received:')
        rospy.loginfo(f'  |- Stamp: {msg.header.stamp}')
        rospy.loginfo(f'  |- Tolerance: {msg.goal.goal_tolerance}')
        rospy.loginfo(f'  |- Time tolerance: {msg.goal.goal_time_tolerance}')
        rospy.loginfo(f'  |- Trajectory:')
        rospy.loginfo(f'  |  |- Joints: ')
        for joint in msg.goal.trajectory.joint_names:
            rospy.loginfo(f'  |  |  |- {joint}')
        rospy.loginfo(f'  |  |- Points:')
        for point_n, point in enumerate(msg.goal.trajectory.points):
            rospy.loginfo(f'  |  |  |- ---------------------------------------')
            rospy.loginfo(f'  |  |  |- Point {point_n}')
            rospy.loginfo(f'  |  |  |- Positions: {point.positions}')
            rospy.loginfo(f'  |  |  |- Velocities: {point.velocities}')
            rospy.loginfo(f'  |  |  |- Accelerations: {point.accelerations}')
            rospy.loginfo(f'  |  |  |- Efforts: {point.effort}')
            rospy.loginfo(f'  |  |  |- Time from start: {point.time_from_start}')

        # Check that the requested joints are the same as the controlled joints
        if len(msg.goal.trajectory.joint_names) != len(self.joint_names):
            rospy.logerr('Requested joints do not match the controlled joints')
            res = FollowJointTrajectoryActionResult()
            res.header.stamp = rospy.Time.now()
            res.status = GoalStatus(status=GoalStatus.REJECTED, goal_id=msg.goal_id)
            res.result.error_code = res.result.INVALID_JOINTS
            self.traj_action_server.result_pub.publish(res)
            return res

        # Check that the requested joints are the same as the controlled joints
        joint_goal2names_map = list(range(len(self.joint_names)))
        names_map2joint_goal = list(range(len(self.joint_names)))
        for joint_msg, joint_st in zip(msg.goal.trajectory.joint_names, self.joint_names):
            if joint_msg == joint_st:
                continue

            if joint_msg not in self.joint_names:
                rospy.logerr(f'Requested joint {joint_msg} not in the controlled joints: {self.joint_names}')
                res = FollowJointTrajectoryActionResult()
                res.header.stamp = rospy.Time.now()
                res.status = GoalStatus(status=GoalStatus.REJECTED, goal_id=msg.goal_id)
                res.result.error_code = res.result.INVALID_JOINTS
                self.traj_action_server.result_pub.publish(res)
                return res

            # If we reach this point, the joint is in the controlled joints but in the wrong order
            # Therefore, we need to compute the correct mapping
            joint_goal2names_map = [msg.goal.trajectory.joint_names.index(joint) for joint in self.joint_names]
            names_map2joint_goal = [joint_goal2names_map.index(i) for i in range(len(self.joint_names))]

        # Execute the trajectory point by point
        fb = FollowJointTrajectoryFeedback()
        trajectory = msg.goal.trajectory
        t_ini = rospy.Time.now()
        for point_id, point in enumerate(trajectory.points):
            # Make sure the joint state is received and recent
            if (self.joint_state is None or
                    self.joint_state.header.stamp < rospy.Time.now() - rospy.Duration().from_sec(0.1)):
                if self.joint_state is None:
                    rospy.logwarn('Joint state not received. Not executing trajectory')
                else:
                    rospy.logwarn(f'Joint state is '
                                  f'{(rospy.Time.now() - self.joint_state.header.stamp).to_sec():.3f }s old. '
                                  f'Not executing trajectory.')
                res = FollowJointTrajectoryActionResult()
                res.header.stamp = rospy.Time.now()
                res.status = GoalStatus(status=GoalStatus.ABORTED, goal_id=msg.goal_id)
                res.result.error_code = res.result.OLD_HEADER_TIMESTAMP
                self.traj_action_server.result_pub.publish(res)
                return res

            # Tolerance depends on the point being the last one
            tolerance = [msg.goal.path_tolerance[i].position for i in range(len(msg.goal.path_tolerance))]
            if tolerance is None or len(tolerance) == 0:
                tolerance = [0.1] * len(self.joint_names)
            if point_id == len(trajectory.points) - 1:
                tolerance = [msg.goal.goal_tolerance[i].position for i in range(len(msg.goal.goal_tolerance))]
                if tolerance is None or len(tolerance) == 0:
                    tolerance = [0.005] * len(self.joint_names)

            # Compute the joint position error
            pos_err = np.array(point.positions)[joint_goal2names_map] - np.array(self.joint_state.position)
            while (np.any(np.abs(pos_err) > tolerance) and
                   not rospy.is_shutdown() and
                   not self.is_preempted):
                # Compute the joint velocity command and send it
                pos_err = np.array(point.positions)[joint_goal2names_map] - np.array(self.joint_state.position)
                vel = self.pid.get_command(
                    state=self.joint_state.position,
                    ref=np.array(point.positions)[joint_goal2names_map]
                )
                # Reorder the velocity command to match the incoming joint state order
                # We assume the joint controller and the joint state orders match
                vel = vel[self.names_map2joint_state]
                self.joint_cmd_pub.publish(Float64MultiArray(data=vel))

                # Publish feedback
                fb.joint_names = msg.goal.trajectory.joint_names
                fb.desired = point
                fb.actual.positions = self.joint_state.position[names_map2joint_goal]
                fb.error.positions = pos_err[names_map2joint_goal]
                status = GoalStatus()
                status.status = GoalStatus.ACTIVE
                status.goal_id = msg.goal_id
                self.traj_action_server.publish_feedback(status, fb)
                self.ctrl_rate.sleep()

                # err_str = ', '.join([f'{e:6.3f}' for e in pos_err])
                # vel_str = ', '.join([f'{v:6.3f}' for v in vel])
                # des_str = ', '.join([f'{v:6.3f}' for v in point.positions])
                # cur_str = ', '.join([f'{v:6.3f}' for v in self.joint_state.position[names_map2joint_goal]])
                # rospy.loginfo(f"Point id: {point_id}")
                # rospy.loginfo(f'Joint error: {err_str}')
                # rospy.loginfo(f'Control cmd: {vel_str}')
                # rospy.loginfo(f'Desired pos: {des_str}')
                # rospy.loginfo(f'Current pos: {cur_str}')

        t_end = rospy.Time.now()
        rospy.loginfo(f'Trajectory executed successfully in {(t_end - t_ini).to_sec():.3f}s')

        # Return the result
        res = FollowJointTrajectoryActionResult()
        res.header.stamp = rospy.Time.now()
        res.status = GoalStatus(status=GoalStatus.SUCCEEDED, goal_id=msg.goal_id)
        res.result.error_code = res.result.SUCCESSFUL
        self.traj_action_server.result_pub.publish(res)
        return res

    def run(self):
        """
        Runs the controller
        """
        self.traj_action_server.start()
        rospy.spin()


def main():
    rospy.init_node('follow_joint_trajectory_controller')

    joint_state_topic = "/pybullet_sim/pm_buddy/joint_states"
    joint_topic = "/pybullet_sim/pm_buddy/arm/joint_vel_cmd"
    trajectory_topic = "/pybullet_sim/pm_buddy/arm/follow_joint_trajectory"

    joint_names = rospy.get_param('~joint_names')
    joint_state_topic = rospy.get_param('~joint_state_topic')
    joint_topic = rospy.get_param('~joint_ctrl_topic')
    trajectory_topic = rospy.get_param('~joint_traj_topic')

    # Parse the list of joint names from the parameter
    joint_names = joint_names.split(' ')

    controller = FollowJointTrajectoryController(joint_names, joint_state_topic, joint_topic, trajectory_topic)
    controller.run()


if __name__ == '__main__':
    main()
