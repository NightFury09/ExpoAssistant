"""The turn guard's config and wiring are consistent. No ROS.

    python3 -m pytest ros2_ws/src/rover_core/test/test_turn_guard_config.py
"""
import ast
import os
import re

import yaml

ROOT = os.path.join(os.path.dirname(__file__), '..', '..', '..', '..')
BRINGUP = os.path.join(ROOT, 'ros2_ws', 'src', 'my_robot_bringup')
CORE = os.path.join(ROOT, 'ros2_ws', 'src', 'rover_core', 'rover_core')

with open(os.path.join(BRINGUP, 'config', 'turn_guard.yaml')) as f:
    CFG = yaml.safe_load(f)
with open(os.path.join(BRINGUP, 'config', 'nav2_params.yaml')) as f:
    NAV2 = yaml.safe_load(f)
with open(os.path.join(CORE, 'turn_guard.py')) as f:
    DECLARED = set(re.findall(r"\bd\('([a-z_0-9]+)'", f.read()))
LAUNCH = os.path.join(BRINGUP, 'launch')


def test_every_section_has_ros_parameters():
    for node, body in CFG.items():
        assert 'ros__parameters' in body, node


def test_every_key_is_declared_by_the_node():
    for key in CFG['turn_guard']['ros__parameters']:
        assert key in DECLARED, 'turn_guard does not declare %r (silently ignored)' % key


def test_straight_radius_matches_the_costmap():
    p = CFG['turn_guard']['ros__parameters']
    for cm in ('local_costmap', 'global_costmap'):
        assert p['straight_radius'] == NAV2[cm][cm]['ros__parameters']['robot_radius']


def test_turn_clearance_is_bigger_than_the_body_sweep():
    p = CFG['turn_guard']['ros__parameters']
    assert p['turn_radius_min'] >= 0.55 and p['input_topic'] == '/cmd_vel_nav2'
    assert p['output_topic'] == '/cmd_vel'


def test_the_routing_remaps_match_the_guard_input():
    with open(os.path.join(LAUNCH, 'guarded_nav2.launch.py')) as f:
        tree = ast.parse(f.read())
    remaps = None
    for node in ast.walk(tree):
        if isinstance(node, ast.Assign) and getattr(node.targets[0], 'id', '') == 'GUARD_REMAPS':
            remaps = ast.literal_eval(node.value)
    assert remaps is not None
    dsts = {d for _, d in remaps}
    assert dsts == {CFG['turn_guard']['ros__parameters']['input_topic']}
    srcs = {s for s, _ in remaps}
    assert srcs == {'cmd_vel_smoothed', 'behavior_server:cmd_vel'}, \
        'both of Nav2s final command publishers must be routed through the guard'


def test_the_master_launch_uses_the_guarded_nav2_and_defaults_it_on():
    with open(os.path.join(LAUNCH, 'master_navigation.launch.py')) as f:
        src = f.read()
    ast.parse(src)
    assert 'guarded_nav2.launch.py' in src
    assert "'use_turn_guard', default_value='true'" in src
    assert "'bringup_launch.py'" not in src, 'Nav2 must only be included through the guard file'
