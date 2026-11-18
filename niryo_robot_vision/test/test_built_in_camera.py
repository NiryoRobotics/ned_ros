#!/usr/bin/env python
"""
Unit tests of the built-in camera stream. They need neither a camera nor a ROS master.

Run them without building the workspace (ROS must be sourced):
    cd niryo_robot_vision && PYTHONPATH=$PYTHONPATH:src python3 -m unittest discover -s test -v
"""
import os
import unittest
from unittest import mock

import cv2
import numpy as np
import yaml

from niryo_robot_vision.implem import built_in_camera
from niryo_robot_vision.implem.built_in_camera import Undistorter

INTRINSICS_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'cam_intrinsics.yaml')
with open(INTRINSICS_PATH) as f:
    INTRINSICS = yaml.safe_load(f)

MTX = np.array(INTRINSICS['mtx'])
DIST = np.array(INTRINSICS['dist'])
CALIBRATED_SIZE = (INTRINSICS['width_img'], INTRINSICS['height_img'])


def make_frame(width, height, seed=0):
    """A blurred noise image: it has gradients everywhere, so any interpolation difference shows up."""
    noise = np.random.RandomState(seed).randint(0, 256, (height, width, 3)).astype(np.uint8)
    return cv2.GaussianBlur(noise, (9, 9), 0)


class TestUndistorter(unittest.TestCase):

    def setUp(self):
        self.undistorter = Undistorter(MTX, DIST, CALIBRATED_SIZE)
        self.frame = make_frame(*CALIBRATED_SIZE)

    def test_matches_cv2_undistort(self):
        expected = cv2.undistort(self.frame, MTX, DIST)

        result = self.undistorter.apply(self.frame, np.empty_like(self.frame))

        np.testing.assert_array_equal(result, expected)

    def test_writes_into_dst_and_computes_the_map_once(self):
        dst = np.empty_like(self.frame)

        with mock.patch.object(cv2, 'initUndistortRectifyMap', wraps=cv2.initUndistortRectifyMap) as init_map:
            results = [self.undistorter.apply(make_frame(*CALIBRATED_SIZE, seed=seed), dst) for seed in range(3)]

        self.assertEqual(init_map.call_count, 1)
        for result in results:
            self.assertIs(result, dst)

    def test_follows_a_frame_size_change(self):
        dst = self.undistorter.apply(self.frame, np.empty_like(self.frame))
        small_frame = make_frame(320, 240)
        expected = cv2.undistort(small_frame, MTX, DIST)

        with mock.patch.object(built_in_camera.rospy, 'logwarn') as logwarn:
            first = self.undistorter.apply(small_frame, dst)
            second = self.undistorter.apply(small_frame, first)

        np.testing.assert_array_equal(first, expected)
        self.assertIs(second, first)
        self.assertEqual(logwarn.call_count, 1)

    def test_does_not_warn_at_the_calibrated_size(self):
        with mock.patch.object(built_in_camera.rospy, 'logwarn') as logwarn:
            self.undistorter.apply(self.frame, np.empty_like(self.frame))

        logwarn.assert_not_called()


if __name__ == '__main__':
    unittest.main()
