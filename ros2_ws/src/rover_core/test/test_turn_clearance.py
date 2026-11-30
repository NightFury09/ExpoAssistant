"""Turn clearance geometry. No ROS.

    python3 -m pytest ros2_ws/src/rover_core/test/test_turn_clearance.py
"""
import math

import numpy as np
import pytest

from rover_core.turn_clearance import (
    TRACK, check_turn, circle_polygon, classify, outline_points, outside_body, swept_radius)


@pytest.mark.parametrize('v,w', [(0.2, 0.0), (-0.2, 0.0), (0.22, 0.02), (0.0, 0.0)])
def test_straight_and_stopped_are_not_turns(v, w):
    assert classify(v, w) == ('straight', None)


def test_a_gentle_arc_counts_as_driving():
    assert classify(0.22, 0.2)[0] == 'straight'          # radius 1.1 m


def test_right_turn_pivots_on_the_right_wheel():
    kind, y = classify(0.0, -0.5)                         # spin right
    assert kind == 'turn' and y == pytest.approx(-TRACK / 2)


def test_left_turn_pivots_on_the_left_wheel():
    kind, y = classify(0.0, 0.5)
    assert kind == 'turn' and y == pytest.approx(TRACK / 2)


def test_a_tight_forward_arc_pivots_on_the_inside_wheel():
    assert classify(0.10, -0.6)[1] == pytest.approx(-TRACK / 2)    # right, r = 0.17 m


def test_reversing_round_an_arc_uses_the_geometric_inside():
    # v < 0, w > 0: the centre of the arc is on the RIGHT (v/w < 0)
    assert classify(-0.10, 0.6)[1] == pytest.approx(-TRACK / 2)


def test_other_modes():
    assert classify(0.1, 0.5, mode='kinematic')[1] == pytest.approx(0.2)
    assert classify(0.0, 0.5, mode='centre')[1] == 0.0


def test_the_swept_radius_about_a_wheel_is_about_half_a_metre_before_the_floor():
    far = swept_radius(-TRACK / 2, pad=0.0, r_min=0.0)
    # far deck corners (+-0.215, +0.22) from the right wheel at y=-0.225
    assert far == pytest.approx(math.hypot(0.215, 0.22 + TRACK / 2), abs=1e-6)
    assert 0.48 < far < 0.51


def test_the_floor_of_0_6_m_applies():
    assert swept_radius(-TRACK / 2) == pytest.approx(0.60)
    assert swept_radius(-TRACK / 2, r_min=0.0, pad=0.05) == pytest.approx(0.545, abs=0.01)


def test_spinning_about_the_centre_sweeps_only_the_body():
    assert swept_radius(0.0, pad=0.0, r_min=0.0) == pytest.approx(math.hypot(0.215, 0.22))


def test_self_hits_on_the_body_are_ignored():
    pts = [(0.215, 0.22), (0.0, 0.245), (-0.2, -0.1), (0.6, 0.0)]   # corner, wheel, deck, real
    kept = outside_body(pts)
    assert kept.tolist() == [[0.6, 0.0]]


def test_a_chair_leg_in_the_far_sweep_blocks_a_right_turn():
    # 0.45 m from the right wheel, out on the LEFT front: the left corner swings into it
    leg = (0.30, -TRACK / 2 + 0.45 * math.sin(math.radians(80)) + 0.0)
    clear, n, near = check_turn([leg], -TRACK / 2, 0.60)
    assert not clear and n == 1 and near < 0.60


def test_the_same_leg_does_not_block_driving_straight_past_it():
    # straight driving is not checked by the guard at all; the costmap handles it
    assert classify(0.2, 0.0)[0] == 'straight'


def test_a_turn_with_room_is_allowed():
    clear, n, _ = check_turn([(1.2, 0.0), (0.0, 1.0), (-0.9, -0.9)], -TRACK / 2, 0.60)
    assert clear and n == 0


def test_the_polygon_contains_its_circle():
    poly = np.array(circle_polygon(0.0, -0.225, 0.6))
    assert np.all(np.hypot(poly[:, 0], poly[:, 1] + 0.225) >= 0.6 - 1e-9)


def test_outline_includes_wheels():
    o = outline_points()
    assert np.max(np.abs(o[:, 1])) == pytest.approx(0.245)
