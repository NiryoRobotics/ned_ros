#!/usr/bin/env python

import unittest
from collections import namedtuple

from niryo_robot_tools_commander.tools_classes import Gripper, ToolValidationException

ToolsState = namedtuple('ToolsState', ['GRIPPER_OK'])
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

    def __init__(self):
        self.calls = []

    def control_gripper(self, gripper_id, position, speed, hold_torque, max_torque):
        self.calls.append({'position': position, 'hold_torque': hold_torque, 'max_torque': max_torque})
        return ToolsState.GRIPPER_OK


def make_gripper(specs):
    ros_command_interface = FakeRosCommandInterface()
    gripper = Gripper(11,
                      'Gripper 1',
                      None,
                      ToolsState(GRIPPER_OK=ToolsState.GRIPPER_OK),
                      ros_command_interface,
                      specs,
                      'ned2')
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


if __name__ == '__main__':
    unittest.main()
