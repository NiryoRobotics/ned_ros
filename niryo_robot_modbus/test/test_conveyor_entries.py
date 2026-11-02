#!/usr/bin/env python3
"""
Unit tests for the conveyor register entries: a register index designates a logical conveyor
number (index 0 = ID_1, index 1 = ID_2), never a position in the feedback list.
Run (needs the built workspace for the message imports):
    source devel/setup.bash && PYTHONPATH=src python3 -m unittest discover -s test -p 'test_conveyor_entries.py' -v
"""
import unittest

from niryo_robot_python_ros_wrapper.ros_wrapper_enums import ConveyorID, ConveyorDirection

from niryo_robot_modbus.mapping.coils import ConveyorAttachedEntries, ConveyorRunningEntries
from niryo_robot_modbus.mapping.input_registers import ConveyorIDEntries


def feedback(number, running=False, speed=0, direction=ConveyorDirection.FORWARD):
    return {
        'conveyor_id': number,
        'connection_state': True,
        'running': running,
        'speed': speed,
        'direction': direction,
    }


class FakeWrapper:

    def __init__(self, feedbacks):
        self.feedbacks = feedbacks
        self.control_calls = []
        self.set_calls = 0
        self.unset_calls = []

    def get_conveyors_feedback(self):
        return list(self.feedbacks)

    def get_conveyors_number(self):
        return [f['conveyor_id'] for f in self.feedbacks]

    def control_conveyor(self, conveyor_id, bool_control_on, speed, direction):
        self.control_calls.append((conveyor_id, bool_control_on, speed, direction))

    def set_conveyor(self):
        self.set_calls += 1
        return ConveyorID.ID_1

    def unset_conveyor(self, conveyor_id):
        self.unset_calls.append(conveyor_id)


class TestConveyorRegisterIndexing(unittest.TestCase):

    def test_index_0_is_id_1_even_when_feedback_is_reversed(self):
        wrapper = FakeWrapper([feedback(ConveyorID.ID_2), feedback(ConveyorID.ID_1)])
        self.assertEqual(ConveyorIDEntries(wrapper, 0).get(), ConveyorID.ID_1.value)
        self.assertEqual(ConveyorIDEntries(wrapper, 1).get(), ConveyorID.ID_2.value)

    def test_index_1_is_id_2_when_only_id_2_connected(self):
        wrapper = FakeWrapper([feedback(ConveyorID.ID_2)])
        self.assertFalse(ConveyorAttachedEntries(wrapper, 0).get())
        self.assertTrue(ConveyorAttachedEntries(wrapper, 1).get())

    def test_index_beyond_numbers_is_not_attached(self):
        wrapper = FakeWrapper([feedback(ConveyorID.ID_1), feedback(ConveyorID.ID_2)])
        self.assertEqual(ConveyorIDEntries(wrapper, 2).get(), ConveyorID.NONE.value)
        self.assertFalse(ConveyorAttachedEntries(wrapper, 2).get())


class TestConveyorRegisterControl(unittest.TestCase):

    def test_control_targets_logical_number(self):
        wrapper = FakeWrapper([feedback(ConveyorID.ID_2, speed=30), feedback(ConveyorID.ID_1, speed=70)])
        ConveyorRunningEntries(wrapper, 0).set(True)
        self.assertEqual(wrapper.control_calls, [(ConveyorID.ID_1, True, 70, ConveyorDirection.FORWARD)])

    def test_control_is_noop_when_not_attached(self):
        wrapper = FakeWrapper([feedback(ConveyorID.ID_2)])
        ConveyorRunningEntries(wrapper, 0).set(True)
        self.assertEqual(wrapper.control_calls, [])

    def test_attached_set_true_scans_only_when_not_attached(self):
        wrapper = FakeWrapper([feedback(ConveyorID.ID_1)])
        ConveyorAttachedEntries(wrapper, 0).set(True)
        ConveyorAttachedEntries(wrapper, 1).set(True)
        self.assertEqual(wrapper.set_calls, 1)

    def test_attached_set_false_unsets_only_when_attached(self):
        wrapper = FakeWrapper([feedback(ConveyorID.ID_2)])
        ConveyorAttachedEntries(wrapper, 0).set(False)
        ConveyorAttachedEntries(wrapper, 1).set(False)
        self.assertEqual(wrapper.unset_calls, [ConveyorID.ID_2])


if __name__ == '__main__':
    unittest.main()
