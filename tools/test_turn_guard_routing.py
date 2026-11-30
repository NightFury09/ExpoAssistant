#!/usr/bin/env python3
"""Is the turn guard really the only way Nav2 reaches the motors? No rover.

Launches guarded_nav2.launch.py (the file master_navigation includes) with the
real Nav2 bringup, the real nav2_params.yaml and a saved map, then asks the ROS
graph who publishes and subscribes what:

  guard on   /cmd_vel       published by turn_guard ONLY
             /cmd_vel_nav2  published by velocity_smoother and behavior_server
             /cmd_vel_nav   controller_server -> velocity_smoother (untouched)
  guard off  /cmd_vel       published by velocity_smoother and behavior_server

Needs the packages built (colcon build --packages-select rover_core
my_robot_bringup) and sourced, because it launches by package name.

    ROS_DOMAIN_ID=88 ROS_LOCALHOST_ONLY=1 python3 tools/test_turn_guard_routing.py
"""
import os
import re
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, '..', 'ros2_ws', 'src', 'my_robot_bringup')
PARAMS = os.path.abspath(os.path.join(SRC, 'config', 'nav2_params.yaml'))
MAP = os.path.abspath(os.path.join(SRC, 'maps', 'room_map_v6.yaml'))
PASS, FAIL = [], []


def check(name, ok, detail=''):
    (PASS if ok else FAIL).append(name)
    print(('PASS  ' if ok else 'FAIL  ') + name + (('  -- ' + detail) if detail else ''))


def endpoints(topic, tries=3):
    """{'PUBLISHER': {nodes}, 'SUBSCRIPTION': {nodes}} for a topic. Asked several
    times and merged: the first answer from a freshly started ros2 daemon can be
    missing nodes that are there."""
    res = {'PUBLISHER': set(), 'SUBSCRIPTION': set()}
    for i in range(tries):
        for k, v in _endpoints_once(topic).items():
            res.setdefault(k, set()).update(v)
        time.sleep(2)
    return res


def _endpoints_once(topic):
    out = subprocess.run(['ros2', 'topic', 'info', '-v', topic], capture_output=True,
                         text=True, timeout=20).stdout
    res = {'PUBLISHER': set(), 'SUBSCRIPTION': set()}
    node = None
    for line in out.splitlines():
        m = re.match(r'\s*Node name:\s*(\S+)', line)
        if m:
            node = m.group(1)
        m = re.match(r'\s*Endpoint type:\s*(\S+)', line)
        if m and node:
            res.setdefault(m.group(1), set()).add(node)
            node = None
    return res


def run(guard):
    tf = [subprocess.Popen(['ros2', 'run', 'tf2_ros', 'static_transform_publisher',
                            '0', '0', '0', '0', '0', '0', 'odom', 'base_link'],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                           start_new_session=True)]
    launch = subprocess.Popen(
        ['ros2', 'launch', 'my_robot_bringup', 'guarded_nav2.launch.py',
         'map:=' + MAP, 'params_file:=' + PARAMS, 'use_turn_guard:=' + guard],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    try:
        time.sleep(22)                      # lifecycle manager configures everything
        return {t: endpoints(t) for t in ('/cmd_vel', '/cmd_vel_nav2', '/cmd_vel_nav')}
    finally:
        for p in [launch] + tf:
            try:
                os.killpg(p.pid, 2)
            except ProcessLookupError:
                pass
        for p in [launch] + tf:
            try:
                p.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, 9)
        time.sleep(3)


def main():
    os.environ.setdefault('ROS_DOMAIN_ID', '88')
    os.environ['ROS_LOCALHOST_ONLY'] = '1'

    g = run('true')
    pub = g['/cmd_vel']['PUBLISHER']
    check('guard on: turn_guard is the only publisher of /cmd_vel', pub == {'turn_guard'},
          str(sorted(pub)))
    pub2 = g['/cmd_vel_nav2']['PUBLISHER']
    check('guard on: smoother and behaviours publish /cmd_vel_nav2',
          {'velocity_smoother', 'behavior_server'} <= pub2, str(sorted(pub2)))
    check('guard on: turn_guard listens on /cmd_vel_nav2',
          'turn_guard' in g['/cmd_vel_nav2']['SUBSCRIPTION'])
    check('guard on: controller -> /cmd_vel_nav -> smoother untouched',
          'controller_server' in g['/cmd_vel_nav']['PUBLISHER'] and
          'velocity_smoother' in g['/cmd_vel_nav']['SUBSCRIPTION'], str(g['/cmd_vel_nav']))

    d = run('false')
    pub = d['/cmd_vel']['PUBLISHER']
    check('guard off: Nav2 publishes /cmd_vel directly, as before',
          {'velocity_smoother', 'behavior_server'} <= pub and 'turn_guard' not in pub,
          str(sorted(pub)))
    check('guard off: nothing on /cmd_vel_nav2', not d['/cmd_vel_nav2']['PUBLISHER'])

    print('\n%d passed, %d failed' % (len(PASS), len(FAIL)))
    return 1 if FAIL else 0


if __name__ == '__main__':
    sys.exit(main())
