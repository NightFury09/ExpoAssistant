#!/usr/bin/env python3
"""Turn guard: dynamic clearance between Nav2 and the motors.

Nav2's final commands (velocity smoother, and Spin/BackUp from the behaviour
server) are remapped to /cmd_vel_nav2 by master_navigation.launch.py. This node
is the only thing that forwards them to /cmd_vel, where the ESP32 listens.

  * Straight driving and gentle arcs: passed through untouched. The costmap's
    0.33 m circle already covers them.
  * A turn: the body swings about the inside wheel and sweeps a circle of
    turn_radius_min (0.60 m) about it. If any obstacle is inside that circle, the
    command is replaced by a stop. Obstacles come from the lidar, the front
    camera scan, and the local costmap's lethal cells (lidar + depth camera).

Why not just make the costmap footprint 0.60 m while turning: Nav2's footprint
clearing ERASES obstacles inside the footprint, and its collision checks only
look along the footprint's outline. A footprint that grows at the start of a
turn would delete or miss exactly the obstacle the turn would hit.

Fails closed: if the lidar is silent, turns are refused (straight driving still
passes; Nav2 is already stopping in that case). If this node is not running,
Nav2 cannot drive at all, which is the right way round.

Manual driving from the console publishes /cmd_vel directly and is NOT guarded:
the operator is watching.

/turn_guard/state   JSON: what it is doing and why
/turn_guard/clearance  PolygonStamped in base_link: the clearance in force now
                    (the 0.33 m circle, or the 0.60 m circle about a wheel)
"""
import json
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point32, PolygonStamped, Twist
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from rover_core.turn_clearance import check_turn, circle_polygon, classify, swept_radius


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def scan_xy(msg):
    """LaserScan -> (N,2) finite points in its own frame."""
    r = np.asarray(msg.ranges, float)
    a = msg.angle_min + msg.angle_increment * np.arange(len(r))
    ok = np.isfinite(r) & (r >= msg.range_min) & (r <= msg.range_max)
    return np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], 1)


def to_base(pts, tx, ty, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.stack([tx + c * pts[:, 0] - s * pts[:, 1],
                     ty + s * pts[:, 0] + c * pts[:, 1]], 1)


class TurnGuard(Node):
    def __init__(self):
        super().__init__('turn_guard')
        d = self.declare_parameter
        self.in_topic = d('input_topic', '/cmd_vel_nav2').value
        self.out_topic = d('output_topic', '/cmd_vel').value
        self.mode = d('pivot_mode', 'inside_wheel').value
        self.track = float(d('track', 0.4495).value)
        self.r_min = float(d('turn_radius_min', 0.60).value)
        self.pad = float(d('pad', 0.05).value)
        self.straight_r = float(d('straight_radius', 0.33).value)
        self.w_min = float(d('w_min', 0.05).value)
        self.arc_max = float(d('arc_max', 0.6).value)
        self.margin = float(d('body_margin', 0.03).value)
        self.scan_topics = list(d('scan_topics', ['/scan', '/front_cam/scan']).value)
        self.lidar_topic = d('lidar_topic', '/scan').value
        self.costmap_topic = d('costmap_topic', '/local_costmap/costmap').value
        self.cost_threshold = int(d('costmap_threshold', 100).value)
        self.max_age = float(d('max_scan_age', 0.5).value)
        self.max_costmap_age = float(d('max_costmap_age', 2.0).value)
        self.base_frame = d('base_frame', 'base_link').value

        self.buf = Buffer()
        TransformListener(self.buf, self)
        self.scans = {}                   # topic -> (monotonic time, (N,2) base points)
        self.cells = None                 # (time, frame, (N,2) lethal cells in grid frame)
        for t in self.scan_topics:
            self.create_subscription(LaserScan, t, self._scan_cb(t), qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, self.costmap_topic, self._on_grid, 1)
        self.create_subscription(Twist, self.in_topic, self._on_cmd, 10)
        self.pub = self.create_publisher(Twist, self.out_topic, 10)
        self.pub_state = self.create_publisher(String, 'turn_guard/state', 1)
        self.pub_poly = self.create_publisher(PolygonStamped, 'turn_guard/clearance', 1)
        self.state = {'mode': 'idle'}
        self.blocked_count = 0
        self.create_timer(0.5, self._publish_state)
        self.get_logger().info('turn guard: %s -> %s, turn clearance %.2f m about the %s'
                               % (self.in_topic, self.out_topic, self.r_min,
                                  'inside wheel' if self.mode == 'inside_wheel' else self.mode))

    # ---- inputs -----------------------------------------------------------
    def _lookup(self, frame):
        try:
            t = self.buf.lookup_transform(self.base_frame, frame, Time(),
                                          timeout=Duration(seconds=0.05))
        except Exception:
            return None
        tr = t.transform.translation
        return tr.x, tr.y, yaw_of(t.transform.rotation)

    def _scan_cb(self, topic):
        def cb(msg):
            tf = self._lookup(msg.header.frame_id)
            if tf is None:
                return
            self.scans[topic] = (time.monotonic(), to_base(scan_xy(msg), *tf))
        return cb

    def _on_grid(self, g):
        data = np.asarray(g.data, np.int16).reshape(g.info.height, g.info.width)
        rr, cc = np.nonzero(data >= self.cost_threshold)
        res = g.info.resolution
        o = g.info.origin.position
        oyaw = yaw_of(g.info.origin.orientation)
        pts = np.stack([(cc + 0.5) * res, (rr + 0.5) * res], 1)
        pts = to_base(pts, o.x, o.y, oyaw)          # cell centres in the grid's frame
        self.cells = (time.monotonic(), g.header.frame_id, pts)

    def _obstacles(self):
        """All recent obstacle points in base_link, and what was missing."""
        now = time.monotonic()
        out, missing = [], []
        for t in self.scan_topics:
            s = self.scans.get(t)
            if s and now - s[0] <= self.max_age:
                out.append(s[1])
            elif t == self.lidar_topic:
                missing.append('lidar')
        if self.cells and now - self.cells[0] <= self.max_costmap_age and len(self.cells[2]):
            # grid frame (odom) -> base_link, at the latest pose
            tf = self._lookup(self.cells[1])
            if tf is not None:
                out.append(to_base(self.cells[2], *tf))
        pts = np.vstack(out) if out else np.zeros((0, 2))
        return pts, missing

    # ---- the guard --------------------------------------------------------
    def _on_cmd(self, cmd):
        v, w = cmd.linear.x, cmd.angular.z
        kind, pivot = classify(v, w, self.track, self.w_min, self.arc_max, self.mode)
        if kind == 'straight':
            self.pub.publish(cmd)
            self._set_state({'mode': 'straight', 'radius': self.straight_r, 'pivot_y': 0.0,
                             'blocked': False, 'v': round(v, 3), 'w': round(w, 3)})
            return
        radius = swept_radius(pivot, pad=self.pad, r_min=self.r_min)
        pts, missing = self._obstacles()
        if 'lidar' in missing:
            clear, n, near, why = False, 0, None, 'no fresh lidar: turns refused until it is back'
        else:
            clear, n, near = check_turn(pts, pivot, radius, self.margin)
            why = '' if clear else '%d obstacle point(s) inside the %.2f m turn circle' % (n, radius)
        if clear:
            self.pub.publish(cmd)
        else:
            self.pub.publish(Twist())          # stop instead of swinging into it
            self.blocked_count += 1
            self.get_logger().warn('turn refused: ' + why, throttle_duration_sec=2.0)
        self._set_state({'mode': 'turn', 'radius': round(radius, 3), 'pivot_y': round(pivot, 3),
                         'blocked': not clear, 'reason': why,
                         'nearest_from_pivot': None if near is None else round(near, 3),
                         'v': round(v, 3), 'w': round(w, 3)})

    def _set_state(self, s):
        changed = (s.get('mode'), s.get('blocked'), s.get('pivot_y')) != (
            self.state.get('mode'), self.state.get('blocked'), self.state.get('pivot_y'))
        s['t'] = time.monotonic()
        self.state = s
        if changed:
            self._publish_state()

    def _publish_state(self):
        s = dict(self.state)
        if s.get('mode') != 'idle' and time.monotonic() - s.get('t', 0) > 1.0:
            s = {'mode': 'idle'}                 # no Nav2 command lately
            self.state = s
        s.pop('t', None)
        s['refused_total'] = self.blocked_count
        m = String()
        m.data = json.dumps(s)
        self.pub_state.publish(m)
        poly = PolygonStamped()
        poly.header.frame_id = self.base_frame
        poly.header.stamp = self.get_clock().now().to_msg()
        cy = s.get('pivot_y', 0.0) if s.get('mode') == 'turn' else 0.0
        r = s.get('radius', self.straight_r) if s.get('mode') == 'turn' else self.straight_r
        poly.polygon.points = [Point32(x=float(x), y=float(y), z=0.0)
                               for x, y in circle_polygon(0.0, cy, r)]
        self.pub_poly.publish(poly)


def main(args=None):
    rclpy.init(args=args)
    node = TurnGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
