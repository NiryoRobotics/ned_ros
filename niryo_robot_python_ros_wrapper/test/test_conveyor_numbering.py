#!/usr/bin/env python3
"""
Unit tests for the conveyor number <-> hardware id correspondence.
Pure Python, no ROS master needed:
    PYTHONPATH=src python3 -m unittest discover -s test -p 'test_conveyor_numbering.py' -v
"""
import unittest

from niryo_robot_python_ros_wrapper.ros_wrapper_enums import ConveyorID
from niryo_robot_python_ros_wrapper.conveyor_numbering import (CONVEYOR_NUMBERS,
                                                               conveyor_id_to_number,
                                                               conveyor_number_to_id)

TTL_ID_1, TTL_ID_2 = 9, 10
CAN_ID_1, CAN_ID_2 = 12, 13
NONE_ID = ConveyorID.NONE.value


class TestConveyorNumbers(unittest.TestCase):

    def test_two_logical_numbers_in_order(self):
        self.assertEqual(CONVEYOR_NUMBERS, (ConveyorID.ID_1, ConveyorID.ID_2))


class TestConveyorIdToNumber(unittest.TestCase):

    def test_ttl_and_can_ids_map_to_numbers(self):
        self.assertEqual(conveyor_id_to_number(TTL_ID_1), ConveyorID.ID_1)
        self.assertEqual(conveyor_id_to_number(TTL_ID_2), ConveyorID.ID_2)
        self.assertEqual(conveyor_id_to_number(CAN_ID_1), ConveyorID.ID_1)
        self.assertEqual(conveyor_id_to_number(CAN_ID_2), ConveyorID.ID_2)

    def test_unknown_id_raises(self):
        with self.assertRaises(ValueError):
            conveyor_id_to_number(8)


class TestConveyorNumberToId(unittest.TestCase):

    def test_in_order_feedback(self):
        self.assertEqual(conveyor_number_to_id(ConveyorID.ID_1, [TTL_ID_1, TTL_ID_2]), TTL_ID_1)
        self.assertEqual(conveyor_number_to_id(ConveyorID.ID_2, [TTL_ID_1, TTL_ID_2]), TTL_ID_2)

    def test_reversed_feedback(self):
        self.assertEqual(conveyor_number_to_id(ConveyorID.ID_1, [TTL_ID_2, TTL_ID_1]), TTL_ID_1)
        self.assertEqual(conveyor_number_to_id(ConveyorID.ID_2, [TTL_ID_2, TTL_ID_1]), TTL_ID_2)

    def test_single_conveyor_on_second_id(self):
        self.assertEqual(conveyor_number_to_id(ConveyorID.ID_2, [TTL_ID_2]), TTL_ID_2)
        self.assertEqual(conveyor_number_to_id(ConveyorID.ID_1, [TTL_ID_2]), NONE_ID)

    def test_number_to_id_returns_none_when_nothing_connected(self):
        self.assertEqual(conveyor_number_to_id(ConveyorID.ID_1, []), NONE_ID)

    def test_number_to_id_prefers_ttl_when_both_present(self):
        self.assertEqual(conveyor_number_to_id(ConveyorID.ID_1, [CAN_ID_1, TTL_ID_1]), TTL_ID_1)

    def test_can_id_used_when_only_can_connected(self):
        self.assertEqual(conveyor_number_to_id(ConveyorID.ID_2, [CAN_ID_2]), CAN_ID_2)

    def test_none_number_gives_none_id(self):
        self.assertEqual(conveyor_number_to_id(ConveyorID.NONE, [TTL_ID_1]), NONE_ID)

    def test_accepts_any_iterable(self):
        self.assertEqual(conveyor_number_to_id(ConveyorID.ID_1, iter((TTL_ID_1,))), TTL_ID_1)


if __name__ == '__main__':
    unittest.main()
