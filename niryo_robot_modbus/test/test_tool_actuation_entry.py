#!/usr/bin/env python3
"""
Unit tests for the tool actuation coil (address 51): it reads 1 when the last tool command was a
grasp (gripper closed, vacuum pump pulled) and 0 otherwise, whatever the position of the tool.
Run (needs the built workspace for the message imports):
    source devel/setup.bash && PYTHONPATH=src python3 -m unittest discover -s test -p 'test_tool_actuation_entry.py' -v
"""
import unittest

from niryo_robot_tools_commander.api.tools_ros_wrapper_enums import ToolID
from niryo_robot_utils import NiryoRosWrapperException
from tools_interface.msg import Tool

from niryo_robot_modbus.mapping.coils import ToolActuationEntry


class FakeWrapper:
    """
    :param tool_state: state published by the hardware for the current tool
    :param open_by_position: what the position of the tool looks like, None for a tool without position
    """

    def __init__(self, tool_id, tool_state, open_by_position=None):
        self.tool_id = tool_id
        self.tool_state = tool_state
        self.open_by_position = open_by_position

    def get_current_tool_id(self):
        return self.tool_id

    def get_current_tool_state(self):
        return self.tool_state

    def is_tool_open(self):
        if self.open_by_position is None:
            raise NiryoRosWrapperException('Tool type is not supported')
        return self.open_by_position


class TestToolActuationRead(unittest.TestCase):

    def test_reads_1_when_the_gripper_is_closed(self):
        wrapper = FakeWrapper(ToolID.GRIPPER_1, Tool.GRIPPER_STATE_CLOSE, open_by_position=False)
        self.assertTrue(ToolActuationEntry(wrapper).get())

    def test_reads_1_when_the_gripper_is_closed_on_an_object_and_its_position_looks_open(self):
        wrapper = FakeWrapper(ToolID.GRIPPER_1, Tool.GRIPPER_STATE_CLOSE, open_by_position=True)
        self.assertTrue(ToolActuationEntry(wrapper).get())

    def test_reads_0_when_the_gripper_is_open(self):
        wrapper = FakeWrapper(ToolID.GRIPPER_1, Tool.GRIPPER_STATE_OPEN, open_by_position=True)
        self.assertFalse(ToolActuationEntry(wrapper).get())

    def test_reads_1_when_the_vacuum_pump_has_pulled_air(self):
        wrapper = FakeWrapper(ToolID.VACUUM_PUMP_1, Tool.VACUUM_PUMP_STATE_PULLED, open_by_position=False)
        self.assertTrue(ToolActuationEntry(wrapper).get())

    def test_reads_0_when_the_vacuum_pump_has_pushed_air(self):
        wrapper = FakeWrapper(ToolID.VACUUM_PUMP_1, Tool.VACUUM_PUMP_STATE_PUSHED, open_by_position=True)
        self.assertFalse(ToolActuationEntry(wrapper).get())

    def test_reads_0_without_error_with_an_electromagnet(self):
        wrapper = FakeWrapper(ToolID.ELECTROMAGNET_1, Tool.TOOL_STATE_PING_OK)
        self.assertFalse(ToolActuationEntry(wrapper).get())

    def test_reads_0_without_error_without_tool(self):
        wrapper = FakeWrapper(ToolID.NONE, Tool.TOOL_STATE_PING_OK)
        self.assertFalse(ToolActuationEntry(wrapper).get())


if __name__ == '__main__':
    unittest.main()
