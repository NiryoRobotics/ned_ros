#!/usr/bin/env python3
"""
Unit tests for NiryoRosWrapper.control_gripper: the torques given by the caller must reach the
matching fields of the control_gripper service request.
Run (needs the built workspace for the message imports):
    source devel/setup.bash && python3 -m unittest discover -s test -p 'test_control_gripper.py' -v
"""
import unittest
from collections import namedtuple

from tools_interface.srv import ToolCommandRequest

from niryo_robot_python_ros_wrapper.ros_wrapper import NiryoRosWrapper

GRIPPER_OK = 0x12
Response = namedtuple('Response', ['state'])


def make_wrapper():
    """
    A wrapper without ROS connection, which records the request sent to the control_gripper service
    """
    wrapper = NiryoRosWrapper.__new__(NiryoRosWrapper)
    wrapper._NiryoRosWrapper__control_gripper_states = {'gripper_ok': GRIPPER_OK}
    wrapper.get_current_tool_id = lambda: 11
    wrapper.requests = []

    def call_service(_service_name, _service_type, *args):
        wrapper.requests.append(ToolCommandRequest(*args))
        return Response(state=GRIPPER_OK)

    wrapper._call_service = call_service
    return wrapper


class TestControlGripperRequest(unittest.TestCase):

    def test_max_torque_and_hold_torque_reach_their_own_field(self):
        wrapper = make_wrapper()

        wrapper.control_gripper(position=1500, speed=500, max_torque=-400, hold_torque=-150)

        request = wrapper.requests[0]
        self.assertEqual(request.max_torque, -400)
        self.assertEqual(request.hold_torque, -150)

    def test_id_position_and_speed_reach_their_own_field(self):
        wrapper = make_wrapper()

        wrapper.control_gripper(position=1500, speed=500, max_torque=-400, hold_torque=-150)

        request = wrapper.requests[0]
        self.assertEqual((request.id, request.position, request.speed), (11, 1500, 500))


if __name__ == '__main__':
    unittest.main()
