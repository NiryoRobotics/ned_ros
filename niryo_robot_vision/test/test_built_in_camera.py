#!/usr/bin/env python
"""
Unit tests of the built-in camera stream. They need neither a camera nor a ROS master.

Run them without building the workspace (ROS must be sourced):
    cd niryo_robot_vision && PYTHONPATH=$PYTHONPATH:src python3 -m unittest discover -s test -v
"""
import os
import time
import unittest
from unittest import mock

import cv2
import numpy as np
import yaml

from niryo_robot_vision.implem import built_in_camera
from niryo_robot_vision.implem.built_in_camera import Rate, Undistorter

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


class FakeClock:
    """A clock that only moves when someone sleeps on it."""

    def __init__(self):
        self.now = 1000.0
        self.sleeps = []

    def time(self):
        return self.now

    def sleep(self, duration):
        self.sleeps.append(duration)
        self.now += duration

    def advance(self, duration):
        self.now += duration


class TestRate(unittest.TestCase):

    def setUp(self):
        self.clock = FakeClock()

    def make_rate(self, hz):
        return Rate(hz, time_fn=self.clock.time, sleep_fn=self.clock.sleep)

    def run_loop(self, rate, processing_times):
        """Runs the acquisition loop on the fake clock and returns the time between two consecutive frames."""
        stamps = []
        for processing_time in processing_times:
            self.clock.advance(processing_time)
            stamps.append(self.clock.time())
            rate.sleep()
        return np.diff(stamps)

    def test_holds_the_configured_period_whatever_the_processing_time(self):
        for hz in (15, 25, 30):
            for processing_time in (0.030, 0.019, 0.001):
                with self.subTest(hz=hz, processing_time=processing_time):
                    periods = self.run_loop(self.make_rate(hz), [processing_time] * 100)

                    np.testing.assert_allclose(periods, 1.0 / hz, atol=1e-9)

    def test_runs_at_the_processing_pace_when_it_is_too_slow(self):
        periods = self.run_loop(self.make_rate(15), [0.080] * 20)

        np.testing.assert_allclose(periods, 0.080, atol=1e-9)
        self.assertEqual(self.clock.sleeps, [])

    def test_does_not_burst_after_a_late_iteration(self):
        periods = self.run_loop(self.make_rate(15), [0.001] * 5 + [0.5] + [0.001] * 20)

        # The late frame comes 0.5 s after the end of the previous sleep
        np.testing.assert_allclose(periods[4], 1.0 / 15 - 0.001 + 0.5, atol=1e-9)
        # Only the frame which follows the late one is read without sleeping, the 0.5 s are not caught up
        np.testing.assert_allclose(periods[5], 0.001, atol=1e-9)
        np.testing.assert_allclose(periods[6:], 1.0 / 15, atol=1e-9)

    def test_reset_forgets_the_time_spent_stopped(self):
        rate = self.make_rate(15)
        self.clock.advance(60)

        rate.reset()
        self.clock.advance(0.001)
        rate.sleep()

        np.testing.assert_allclose(self.clock.sleeps, [1.0 / 15 - 0.001], atol=1e-9)

    def test_does_not_use_the_system_clock(self):
        """The system clock can jump (NTP sync after boot), which would freeze the stream or make it burst."""
        with mock.patch.object(time, 'time', side_effect=AssertionError('system clock used')):
            with mock.patch.object(time, 'monotonic', wraps=time.monotonic) as monotonic:
                Rate(1000).sleep()

        self.assertTrue(monotonic.called)


if __name__ == '__main__':
    unittest.main()
