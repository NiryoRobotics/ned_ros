import time
from dataclasses import dataclass
from threading import Thread, Event
from typing import Callable, Optional, Tuple

import cv2
import numpy as np

import rospy
from .abstract_stream import AbstractStream


@dataclass
class CameraConfig:
    acquisition_rate: int
    mtx: np.ndarray
    dist: np.ndarray
    width_img: float
    height_img: float
    flip: bool = False

    def to_ros_camera_info(self):
        """Converts the camera configuration to a ROS message."""
        from sensor_msgs.msg import CameraInfo
        msg = CameraInfo()
        msg.width = int(self.width_img)
        msg.height = int(self.height_img)
        msg.K = self.mtx.flatten().tolist()
        msg.D = self.dist.flatten().tolist()
        return msg


class Undistorter:
    """
    Corrects the lens distortion of the camera frames.
    Compute the undistortion map only once per frame size, and apply it on every frame.
    """

    def __init__(self, mtx: np.ndarray, dist: np.ndarray, calibrated_size: Tuple[int, int]):
        """
        :param mtx: Camera matrix
        :param dist: Distortion coefficients
        :param calibrated_size: (width, height) of the frames the camera matrix was calibrated for
        """
        self.__mtx = mtx
        self.__dist = dist
        self.__calibrated_size = tuple(calibrated_size)
        self.__maps = None
        self.__maps_size = None  # (width, height) of the frames the maps were computed for

    def apply(self, src: np.ndarray, dst: np.ndarray) -> np.ndarray:
        """
        Undistorts src into dst.
        :param src: The frame to undistort
        :param dst: The array to write into. It is only used if it has the shape of src.
        :return: The undistorted frame: dst, or a new array if dst does not have the shape of src
        """
        size = src.shape[1::-1]
        if size != self.__maps_size:
            if size != self.__calibrated_size:
                rospy.logwarn(f'Camera frame size {size} differs from the calibrated size {self.__calibrated_size}, '
                              'the undistortion may be inaccurate')
            self.__maps = cv2.initUndistortRectifyMap(self.__mtx, self.__dist, None, self.__mtx, size, cv2.CV_16SC2)
            self.__maps_size = size

        if dst.shape != src.shape:
            dst = np.empty_like(src)
        return cv2.remap(src, *self.__maps, cv2.INTER_LINEAR, dst=dst, borderMode=cv2.BORDER_CONSTANT)


class Rate:
    """
    Paces a loop at a fixed frequency.

    It uses the monotonic clock: the system clock can jump (NTP sync after boot), which would freeze the loop or make
    it burst.
    """

    def __init__(self,
                 hz: int,
                 time_fn: Optional[Callable[[], float]] = None,
                 sleep_fn: Optional[Callable[[float], None]] = None):
        """
        :param hz: Frequency of the loop
        :param time_fn: Clock to use, time.monotonic by default
        :param sleep_fn: Sleep function to use, time.sleep by default
        """
        self.__interval = 1.0 / hz
        self.__time_fn = time.monotonic if time_fn is None else time_fn
        self.__sleep_fn = time.sleep if sleep_fn is None else sleep_fn
        self.__next_time = self.__time_fn()

    def reset(self):
        """Restarts the pace from now. To call when the loop starts again after a pause."""
        self.__next_time = self.__time_fn()

    def sleep(self):
        """Sleeps until the next deadline. If the loop is late, it restarts from now without catching up."""
        self.__next_time += self.__interval
        delay = self.__next_time - self.__time_fn()
        if delay > 0:
            self.__sleep_fn(delay)
        else:
            self.__next_time = self.__time_fn()


class Stream(AbstractStream):

    def __init__(self, camera_index: int, config: CameraConfig, publish_frame_cb: Callable[[np.ndarray], None]):
        """
        Initializes the camera stream.
        :param camera_index: Index of the camera to use (0 for the first camera, 1 for the second, etc.)
        :param config: Camera configuration
        :param publish_frame_cb: Callback function to publish the frame
        """
        super().__init__(publish_frame_cb)
        self.__camera_index = camera_index
        self.__config = config

        self._frame = np.zeros((int(config.height_img), int(config.width_img), 3), dtype=np.uint8)
        self.__acquisition_thread = None
        self.__stop_acquisition = Event()
        self.__rate = Rate(config.acquisition_rate)
        self.__undistorter = Undistorter(config.mtx, config.dist, (int(config.width_img), int(config.height_img)))

    def __del__(self):
        try:
            self.stop()
        except RuntimeError:
            pass

    @property
    def is_available(self) -> bool:
        """Checks if the camera is available."""
        if self.is_active:
            return True

        tmp_video_stream = cv2.VideoCapture(self.__camera_index)
        is_opened = tmp_video_stream.isOpened()
        tmp_video_stream.release()
        return is_opened

    def start(self):
        """Starts the video stream."""

        if self.__acquisition_thread is not None:
            raise RuntimeError("Video stream is already started")

        self.__stop_acquisition.clear()
        self.__rate.reset()
        self.__acquisition_thread = Thread(target=self.__loop, daemon=True)
        self.__acquisition_thread.start()

    def stop(self):
        if self.__acquisition_thread is None:
            raise RuntimeError("Video stream is already stopped")

        self.__stop_acquisition.set()
        self.__acquisition_thread.join()
        self.__acquisition_thread = None
        self.__stop_acquisition.clear()

    def __process_frame(self, frame: np.ndarray):
        """Processes the frame (e.g., flips it)."""
        if self.__config.flip:
            cv2.flip(frame, -1, dst=frame)

        self._frame = self.__undistorter.apply(frame, self._frame)
        self._post_process()

    def __loop(self):
        video_stream = cv2.VideoCapture(self.__camera_index)
        if not video_stream.isOpened():
            raise RuntimeError("Can't connect to the camera")

        # This loop ensure the stream always restart after an error
        while not self.__stop_acquisition.is_set():

            # Main acquisition loop
            while video_stream.isOpened():
                if self.__stop_acquisition.is_set():
                    video_stream.release()
                    break

                ret, frame = video_stream.read()
                if not ret:
                    rospy.logwarn('Failed to read frame from camera')
                    break

                self.__process_frame(frame)
                try:
                    self._publish_frame(self._frame)
                except Exception as e:
                    rospy.logerr(f'Failed to publish frame: {e}')
                self.__rate.sleep()

            # If we end up here, it means either the camera is not available anymore or we failed to get a frame
            while not video_stream.isOpened() or video_stream.grab() is False:
                if self.__stop_acquisition.is_set():
                    video_stream.release()
                    break

                time.sleep(1)
                video_stream.open(self.__camera_index)

    @property
    def is_active(self) -> bool:
        return self.__acquisition_thread is not None and not self.__stop_acquisition.is_set()
