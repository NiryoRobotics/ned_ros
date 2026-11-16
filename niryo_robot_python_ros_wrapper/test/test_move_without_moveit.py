#!/usr/bin/env python3
"""
move_without_moveit sends its trajectory straight to the joint trajectory controller.
The goal must not depend on the system clock, which may differ from the controller time
(SN-1281), and a goal the controller did not execute must never be reported as done.
"""

import unittest

import numpy as np
import rospy
import rostest
from actionlib_msgs.msg import GoalID
from control_msgs.msg import FollowJointTrajectoryActionGoal, FollowJointTrajectoryResult

from niryo_robot_msgs.srv import Trigger
from niryo_robot_python_ros_wrapper.ros_wrapper import NiryoRosWrapper
from niryo_robot_utils.niryo_ros_wrapper_exceptions import NiryoRosWrapperException

HOME = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
TARGET = [0.5, -0.2, 0.1, 0.0, 0.3, 0.0]
FAR_TARGET = [1.5, -0.2, 0.1, 0.0, 0.3, 0.0]
OUT_OF_LIMITS_TARGET = [9.0, 0.0, 0.0, 0.0, 0.0, 0.0]


class TestMoveWithoutMoveit(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.robot = NiryoRosWrapper()
        cls.action_ns = rospy.get_param("/niryo_robot_arm_commander/joint_controller_name") + "/follow_joint_trajectory"

    def setUp(self):
        self.goals = []
        self.cancels = []
        self.subscribers = [
            rospy.Subscriber(self.action_ns + "/goal", FollowJointTrajectoryActionGoal, self.goals.append),
            rospy.Subscriber(self.action_ns + "/cancel", GoalID, self.cancels.append),
        ]
        self.go_home()

    def go_home(self):
        self.robot.move_joints(*HOME)

    def recover_from_aborted_goal(self):
        # the controller keeps following an aborted trajectory until it is reset,
        # and the abort is reported as a collision, which blocks the next moves
        rospy.ServiceProxy('/niryo_robot/joints_interface/steppers_reset_controller', Trigger)()
        rospy.sleep(0.5)
        self.robot.clear_collision_detected()

    def joints(self):
        return list(self.robot.get_joints())

    def tearDown(self):
        for subscriber in self.subscribers:
            subscriber.unregister()

    def wait_until(self, condition, timeout=3.0):
        deadline = rospy.Time.now() + rospy.Duration(timeout)
        while not condition() and rospy.Time.now() < deadline:
            rospy.sleep(0.05)
        return condition()

    def test_reaches_the_target(self):
        error_code, message = self.robot.move_without_moveit(TARGET, 2)

        self.assertEqual(error_code, FollowJointTrajectoryResult.SUCCESSFUL, message)
        np.testing.assert_almost_equal(self.joints(), TARGET, decimal=2)

    def test_goal_starts_on_reception_whatever_the_system_clock(self):
        rospy.sleep(0.5)  # let the goal of the move to HOME reach the subscriber
        goals_before = len(self.goals)

        self.robot.move_without_moveit(TARGET, 2)

        self.assertTrue(self.wait_until(lambda: len(self.goals) == goals_before + 1),
                        "expected exactly one goal sent to the controller")
        stamp = self.goals[-1].goal.trajectory.header.stamp
        self.assertTrue(stamp.is_zero(), "the goal is stamped with the system clock: {}".format(stamp.to_sec()))

    def test_goal_aborted_by_the_controller_raises(self):
        self.addCleanup(self.recover_from_aborted_goal)

        with self.assertRaises(NiryoRosWrapperException):
            self.robot.move_without_moveit(OUT_OF_LIMITS_TARGET, 2)

    def test_timeout_cancels_the_goal(self):
        # shorten the wait to 0.5 s on a 6 s motion: for the wrapper, the controller does not answer in time
        client = self.robot._NiryoRosWrapper__follow_joint_traj_nac.action_server
        real_wait_for_result = client.wait_for_result
        client.wait_for_result = lambda timeout=rospy.Duration(): real_wait_for_result(timeout=rospy.Duration(0.5))
        try:
            with self.assertRaises(NiryoRosWrapperException):
                self.robot.move_without_moveit(FAR_TARGET, 6)
        finally:
            client.wait_for_result = real_wait_for_result

        self.assertTrue(self.wait_until(lambda: len(self.cancels) >= 1), "the goal was left active in the controller")
        rospy.sleep(1.0)
        stopped_at = self.joints()
        rospy.sleep(1.0)
        np.testing.assert_almost_equal(self.joints(), stopped_at, decimal=3)
        self.assertLess(stopped_at[0], FAR_TARGET[0] - 0.5, "the robot went on towards the target after the timeout")


if __name__ == '__main__':
    rospy.init_node('niryo_robot_test_move_without_moveit')
    NiryoRosWrapper.wait_for_nodes_initialization(simulation_mode=True)
    rostest.rosrun("niryo_robot_python_ros_wrapper", "test_move_without_moveit", TestMoveWithoutMoveit)
