#!/usr/bin/env python3
"""The real turn_guard node against fake sensors and fake Nav2 commands. No rover.

Publishes the lidar TF (rear, facing backwards, as in rover.urdf), a /scan with
obstacles placed in base_link coordinates, an optional costmap, and commands on
/cmd_vel_nav2. Reads what the guard lets through on /cmd_vel.

    ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1 python3 tools/test_turn_guard.py
"""
import json
import math
import os
import subprocess
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PolygonStamped, Twist
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.join(HERE, '..', 'ros2_ws', 'src', 'rover_core')
LIDAR_X, LIDAR_Z = -0.155, 0.275          # rover.urdf, yaw pi
PIVOT_R = -0.4495 / 2                    # right wheel
PASS, FAIL = [], []


def check(name, ok, detail=''):
    (PASS if ok else FAIL).append(name)
    print(('PASS  ' if ok else 'FAIL  ') + name + (('  -- ' + detail) if detail else ''))


def scan_with(points_base, n=720):
    """A lidar scan whose returns are the given base_link (x, y) points."""
    ranges = [math.inf] * n
    for x, y in points_base:
        lx, ly = -(x - LIDAR_X), -y           # into the lidar frame (yaw pi)
        b = int(round((math.atan2(ly, lx) + math.pi) / (2 * math.pi / n))) % n
        ranges[b] = min(ranges[b], math.hypot(lx, ly))
    s = LaserScan()
    s.header.frame_id = 'laser_frame'
    s.angle_min, s.angle_increment = -math.pi, 2 * math.pi / n
    s.angle_max = s.angle_min + s.angle_increment * (n - 1)
    s.range_min, s.range_max = 0.15, 12.0
    s.ranges = ranges
    return s


class Rig(Node):
    def __init__(self):
        super().__init__('turn_guard_rig')
        self.pub_scan = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel_nav2', 10)
        self.pub_grid = self.create_publisher(OccupancyGrid, '/local_costmap/costmap', 1)
        self.out, self.state, self.poly = [], None, None
        self.create_subscription(Twist, '/cmd_vel', self.out.append, 10)
        self.create_subscription(String, '/turn_guard/state',
                                 lambda m: setattr(self, 'state', json.loads(m.data)), 10)
        self.create_subscription(PolygonStamped, '/turn_guard/clearance',
                                 lambda m: setattr(self, 'poly', m), 10)
        self.scan = scan_with([])
        self.scanning = True
        self.create_timer(0.1, self._tick)

    def _tick(self):
        if self.scanning:
            self.scan.header.stamp = self.get_clock().now().to_msg()
            self.pub_scan.publish(self.scan)

    def spin(self, s):
        end = time.time() + s
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def send(self, v, w, seconds=0.6):
        """Send a command for a while; return what came out."""
        self.out.clear()
        end = time.time() + seconds
        while time.time() < end:
            t = Twist()
            t.linear.x, t.angular.z = float(v), float(w)
            self.pub_cmd.publish(t)
            self.spin(0.1)
        self.spin(0.2)
        return list(self.out)


def passed(out, v, w):
    return bool(out) and all(abs(o.linear.x - v) < 1e-6 and abs(o.angular.z - w) < 1e-6 for o in out)


def stopped(out):
    return bool(out) and all(o.linear.x == 0.0 and o.angular.z == 0.0 for o in out)


def grid_with_cell(x, y, value=100, res=0.05, size=80):
    g = OccupancyGrid()
    g.header.frame_id = 'odom'
    g.info.resolution, g.info.width, g.info.height = res, size, size
    g.info.origin.position.x = g.info.origin.position.y = -size * res / 2
    g.info.origin.orientation.w = 1.0
    data = np.zeros((size, size), np.int8)
    data[int((y + size * res / 2) / res), int((x + size * res / 2) / res)] = value
    g.data = data.ravel().tolist()
    return g


def main():
    os.environ.setdefault('ROS_DOMAIN_ID', '87')
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    env = dict(os.environ, PYTHONPATH=os.path.abspath(PKG) + os.pathsep + os.environ.get('PYTHONPATH', ''))
    procs = []

    def start(cmd):
        procs.append(subprocess.Popen(cmd, env=env, stdout=subprocess.DEVNULL,
                                      stderr=subprocess.DEVNULL, start_new_session=True))
    start(['ros2', 'run', 'tf2_ros', 'static_transform_publisher', '0', '0', '0', '0', '0', '0',
           'odom', 'base_link'])
    start(['ros2', 'run', 'tf2_ros', 'static_transform_publisher', str(LIDAR_X), '0', str(LIDAR_Z),
           str(math.pi), '0', '0', 'base_link', 'laser_frame'])
    start([sys.executable, '-m', 'rover_core.turn_guard', '--ros-args',
           '-p', "scan_topics:=['/scan']"])
    rclpy.init()
    rig = None
    try:
        rig = Rig()
        rig.spin(3.0)
        leg = (0.30, 0.22)        # left-front, 0.30 m ahead: the left corner swings into it
        # 1. straight driving is never touched, even right beside an obstacle
        rig.scan = scan_with([(0.0, 0.40), leg])
        rig.spin(0.5)
        out = rig.send(0.2, 0.0)
        check('straight: passed through unchanged beside an obstacle', passed(out, 0.2, 0.0))
        out = rig.send(0.22, 0.15)
        check('gentle arc: passed through (counts as driving)', passed(out, 0.22, 0.15))
        check('clearance shown is the 0.33 m circle when driving',
              rig.poly is not None and abs(max(math.hypot(p.x, p.y) for p in rig.poly.polygon.points) - 0.33) < 0.02)

        # 2. right turn with the leg in the sweep about the right wheel
        out = rig.send(0.0, -0.5)
        check('right turn with a leg in the sweep: stopped', stopped(out))
        check('state says blocked, pivot on the right wheel',
              bool(rig.state) and rig.state.get('blocked') is True and
              abs(rig.state.get('pivot_y', 0) - PIVOT_R) < 1e-3, str(rig.state))
        ys = [p.y for p in rig.poly.polygon.points] if rig.poly else [0]
        check('clearance shown is a 0.60 m circle about the right wheel',
              abs((max(ys) + min(ys)) / 2 - PIVOT_R) < 0.01 and abs((max(ys) - min(ys)) / 2 - 0.60) < 0.03)

        # 3. move the leg out of reach: the same turn goes through
        rig.scan = scan_with([(1.5, 0.0), (0.0, 1.2)])
        rig.spin(0.5)
        out = rig.send(0.0, -0.5)
        check('right turn with room: passed through', passed(out, 0.0, -0.5))

        # 4. left turn pivots on the LEFT wheel: an obstacle out on the far right
        #    (0.55 m from the left wheel) blocks it
        rig.scan = scan_with([(0.15, -0.30)])
        rig.spin(0.5)
        out = rig.send(0.0, 0.5)
        check('left turn, obstacle in the sweep about the left wheel: stopped', stopped(out),
              str(rig.state))

        # 5. self-hits on the body (corner bumpers) never block a turn
        rig.scan = scan_with([(0.215, 0.22), (0.215, -0.22), (-0.21, 0.21)])
        rig.spin(0.5)
        out = rig.send(0.0, -0.5)
        check('returns on the rover\'s own corners are ignored', passed(out, 0.0, -0.5),
              str(rig.state))

        # 6. the costmap's lethal cells count too (depth camera, remembered lidar)
        rig.scan = scan_with([])
        rig.pub_grid.publish(grid_with_cell(0.30, 0.22))
        rig.spin(0.6)
        out = rig.send(0.0, -0.5)
        check('a lethal costmap cell in the sweep: stopped', stopped(out), str(rig.state))
        rig.pub_grid.publish(grid_with_cell(1.5, 1.5))
        rig.spin(0.6)
        out = rig.send(0.0, -0.5)
        check('and the turn goes once the costmap is clear', passed(out, 0.0, -0.5))

        # 7. lidar goes silent: turns are refused, straight still passes
        rig.scanning = False
        rig.spin(1.0)
        out = rig.send(0.0, -0.5)
        check('no lidar: turn refused', stopped(out), str(rig.state))
        check('and the reason says so', bool(rig.state) and 'lidar' in (rig.state.get('reason') or ''))
        out = rig.send(0.2, 0.0)
        check('no lidar: straight still passes (Nav2 itself stops on a dead lidar)', passed(out, 0.2, 0.0))
        rig.scanning = True
        rig.spin(0.5)
        out = rig.send(0.0, -0.5)
        check('lidar back: turn allowed again', passed(out, 0.0, -0.5))

        # 8. the guard publishes nothing on its own: it never fights manual driving
        rig.out.clear()
        rig.spin(1.5)
        check('no input, no output (does not fight the console)', not rig.out, '%d msgs' % len(rig.out))
    finally:
        if rig is not None:
            rig.destroy_node()
        rclpy.shutdown()
        for p in procs:
            try:
                os.killpg(p.pid, 15)
            except ProcessLookupError:
                pass
        for p in procs:
            try:
                p.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, 9)
    print('\n%d passed, %d failed' % (len(PASS), len(FAIL)))
    return 1 if FAIL else 0


if __name__ == '__main__':
    sys.exit(main())
