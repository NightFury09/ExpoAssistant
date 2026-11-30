"""Fill a sensor_msgs/Image from a BGR numpy frame, fast.

Why this exists: assigning `bytes` to Image.data makes rclpy validate the 921,600
elements of a 640x480 frame one by one in Python. Measured on the Orin Nano that
is ~150 ms per frame, which capped the camera at ~4 Hz while the device itself
delivers 30. An array.array('B') takes rclpy's fast path: 0.24 ms.
"""
import array

import numpy as np
from sensor_msgs.msg import Image


def bgr_to_msg(frame, header):
    """BGR uint8 (H, W, 3) -> Image with `header`."""
    msg = Image()
    msg.header = header
    msg.height, msg.width = int(frame.shape[0]), int(frame.shape[1])
    msg.encoding = 'bgr8'
    msg.step = msg.width * 3
    msg.data = array.array('B', np.ascontiguousarray(frame, dtype=np.uint8).tobytes())
    return msg


def msg_to_bgr(msg):
    """Image (bgr8) -> a read-only (H, W, 3) view of its data; no copy."""
    return np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
