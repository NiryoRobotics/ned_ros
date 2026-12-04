#!/usr/bin/env python

import unittest
from collections import namedtuple

from niryo_robot_tools_commander.tools_classes import Gripper, ToolValidationException

ToolsState = namedtuple(
    'ToolsState',
    ['PING_OK', 'PING_ERROR', 'WRONG_ID', 'TIMEOUT', 'HARDWARE_ERROR', 'GRIPPER_OK', 'ROS_COMMUNICATION_PROBLEM'])
TOOLS_STATE = ToolsState(PING_OK=0x01,
                         PING_ERROR=0x02,
                         WRONG_ID=0x03,
                         TIMEOUT=0x04,
                         HARDWARE_ERROR=0x05,
                         GRIPPER_OK=0x12,
                         ROS_COMMUNICATION_PROBLEM=0xA0)
Command = namedtuple('Command', ['speed', 'max_torque_percentage', 'hold_torque_percentage'])

# Values are all different to tell which one is used. Torques are in mA, negative to close (Ned2, Ned3pro)
CURRENT_BASED_SPECS = {
    'open_position': 2300,
    'open_hold_torque': 120,
    'open_max_torque': 350,
    'close_position': 800,
    'close_hold_torque': -150,
    'close_max_torque': -400,
    'torque_limit': {
        'min': -500, 'max': 500
    },
}

# Ned and One grippers: torques are a positive motor load (0 - 1023) and there is no torque limit in the config
LOAD_BASED_SPECS = {
    'open_position': 600,
    'open_hold_torque': 128,
    'open_max_torque': 1023,
    'close_position': 230,
    'close_hold_torque': 160,
    'close_max_torque': 1000,
}


class FakeRosCommandInterface:

    def __init__(self, state):
        self.calls = []
        self.services = []
        self.state = state

    def open_gripper(self, gripper_id, position, speed, hold_torque, max_torque):
        return self.__call('open_gripper', position, hold_torque, max_torque)

    def close_gripper(self, gripper_id, position, speed, hold_torque, max_torque):
        return self.__call('close_gripper', position, hold_torque, max_torque)

    def __call(self, service, position, hold_torque, max_torque):
        self.services.append(service)
        self.calls.append({'position': position, 'hold_torque': hold_torque, 'max_torque': max_torque})
        return self.state


def make_gripper(specs, state=TOOLS_STATE.GRIPPER_OK):
    ros_command_interface = FakeRosCommandInterface(state)
    gripper = Gripper(11, 'Gripper 1', None, TOOLS_STATE, ros_command_interface, specs, 'ned2')
    return gripper, ros_command_interface


class TestGripperTorques(unittest.TestCase):

    def test_close_moves_with_close_max_torque_and_holds_with_close_hold_torque(self):
        gripper, ros_command_interface = make_gripper(CURRENT_BASED_SPECS)

        gripper.close_gripper(Command(speed=500, max_torque_percentage=100, hold_torque_percentage=100))

        self.assertEqual(ros_command_interface.calls, [{'position': 800, 'hold_torque': -150, 'max_torque': -400}])

    def test_open_moves_with_open_max_torque_and_holds_with_open_hold_torque(self):
        gripper, ros_command_interface = make_gripper(CURRENT_BASED_SPECS)

        gripper.open_gripper(Command(speed=500, max_torque_percentage=100, hold_torque_percentage=100))

        self.assertEqual(ros_command_interface.calls, [{'position': 2300, 'hold_torque': 120, 'max_torque': 350}])

    def test_percentages_scale_each_torque_separately(self):
        gripper, ros_command_interface = make_gripper(CURRENT_BASED_SPECS)

        gripper.close_gripper(Command(speed=500, max_torque_percentage=50, hold_torque_percentage=20))

        self.assertEqual(ros_command_interface.calls, [{'position': 800, 'hold_torque': -30, 'max_torque': -200}])

    def test_close_without_torque_limit_in_config_uses_the_configured_torques(self):
        gripper, ros_command_interface = make_gripper(LOAD_BASED_SPECS)

        gripper.close_gripper(Command(speed=500, max_torque_percentage=100, hold_torque_percentage=100))

        self.assertEqual(ros_command_interface.calls, [{'position': 230, 'hold_torque': 160, 'max_torque': 1000}])


class TestGripperServices(unittest.TestCase):
    """
    The hardware publishes "open" or "close" as the tool state according to the service called,
    clients such as NiryoStudio and the modbus server rely on it
    """

    def test_open_calls_the_open_gripper_service(self):
        gripper, ros_command_interface = make_gripper(CURRENT_BASED_SPECS)

        gripper.open_gripper(Command(speed=500, max_torque_percentage=100, hold_torque_percentage=100))

        self.assertEqual(ros_command_interface.services, ['open_gripper'])

    def test_close_calls_the_close_gripper_service(self):
        gripper, ros_command_interface = make_gripper(CURRENT_BASED_SPECS)

        gripper.close_gripper(Command(speed=500, max_torque_percentage=100, hold_torque_percentage=100))

        self.assertEqual(ros_command_interface.services, ['close_gripper'])


class TestGripperCommandValidation(unittest.TestCase):

    def test_percentages_up_to_100_are_accepted(self):
        gripper, _ = make_gripper(CURRENT_BASED_SPECS)

        gripper.validate_command(Command(speed=500, max_torque_percentage=100, hold_torque_percentage=100))
        gripper.validate_command(Command(speed=500, max_torque_percentage=0, hold_torque_percentage=0))

    def test_max_torque_percentage_above_100_is_refused(self):
        gripper, _ = make_gripper(CURRENT_BASED_SPECS)

        with self.assertRaises(ToolValidationException):
            gripper.validate_command(Command(speed=500, max_torque_percentage=101, hold_torque_percentage=100))

    def test_hold_torque_percentage_above_100_is_refused(self):
        gripper, _ = make_gripper(CURRENT_BASED_SPECS)

        with self.assertRaises(ToolValidationException):
            gripper.validate_command(Command(speed=500, max_torque_percentage=100, hold_torque_percentage=255))


class TestGripperCommandResult(unittest.TestCase):
    COMMAND = Command(speed=500, max_torque_percentage=100, hold_torque_percentage=100)

    def test_command_succeeds_when_the_gripper_is_ok(self):
        gripper, _ = make_gripper(CURRENT_BASED_SPECS, TOOLS_STATE.GRIPPER_OK)

        success, _ = gripper.close_gripper(self.COMMAND)

        self.assertTrue(success)

    def test_command_fails_when_the_gripper_did_not_stop_in_time(self):
        gripper, _ = make_gripper(CURRENT_BASED_SPECS, TOOLS_STATE.TIMEOUT)

        success, message = gripper.close_gripper(self.COMMAND)

        self.assertFalse(success)
        self.assertIn('Timeout', message)

    def test_command_fails_when_the_gripper_motor_is_in_error(self):
        gripper, _ = make_gripper(CURRENT_BASED_SPECS, TOOLS_STATE.HARDWARE_ERROR)

        success, message = gripper.close_gripper(self.COMMAND)

        self.assertFalse(success)
        self.assertIn('motor error', message)


if __name__ == '__main__':
    unittest.main()
