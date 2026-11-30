"""Filling an Image must be fast and lossless (needs ROS sourced, like the odometry test).

    python3 -m pytest ros2_ws/src/rover_core/test/test_ros_image.py
"""
import time

import numpy as np
from std_msgs.msg import Header

from rover_core.ros_image import bgr_to_msg, msg_to_bgr


def test_round_trip_is_lossless():
    frame = np.random.default_rng(0).integers(0, 255, (480, 640, 3), np.uint8)
    msg = bgr_to_msg(frame, Header())
    assert (msg.height, msg.width, msg.step, msg.encoding) == (480, 640, 1920, 'bgr8')
    assert np.array_equal(msg_to_bgr(msg), frame)


def test_a_non_contiguous_frame_is_handled():
    frame = np.random.default_rng(1).integers(0, 255, (480, 640, 3), np.uint8)[::2, ::2]
    assert np.array_equal(msg_to_bgr(bgr_to_msg(frame, Header())), frame)


def test_filling_an_image_is_fast():
    # Assigning bytes took ~150 ms per 640x480 frame on the Nano (4 Hz camera).
    frame = np.zeros((480, 640, 3), np.uint8)
    t = time.perf_counter()
    for _ in range(10):
        bgr_to_msg(frame, Header())
    per_frame = (time.perf_counter() - t) / 10
    assert per_frame < 0.03, 'building an Image took %.0f ms' % (per_frame * 1000)
