"""How much room does the rover need RIGHT NOW? Pure geometry, no ROS.

Driving straight, the rover needs its own body plus a margin: the costmap's
0.33 m circle, unchanged. Turning, it does not spin about its centre. On this
rover the inside wheel stays put and the outside wheel drives round it, so the
body swings about the INSIDE WHEEL (right wheel for a right turn), and the far
corners sweep a circle of ~0.5 m about that wheel. That is the clearance that
matters during a turn, and only during a turn.

turn_guard.py uses this to refuse a turn when anything is inside the swept
circle, and to pass every straight command through untouched.

Frames: base_link, x forward, y left. Twist sign convention: w > 0 turns left.
"""
import math

import numpy as np

# rover.urdf: deck 0.43 x 0.44 m centred on base_link; wheels r=0.05, 0.05 wide,
# axle on y = +-0.22. The firmware's WHEEL_SEPARATION is 0.4495 m.
TRACK = 0.4495
DECK = (-0.215, 0.215, -0.22, 0.22)               # x_min, x_max, y_min, y_max
WHEELS = [(-0.05, 0.05, 0.195, 0.245), (-0.05, 0.05, -0.245, -0.195)]


def outline_points(deck=DECK, wheels=WHEELS):
    """Corner points of everything that can hit something, base frame."""
    pts = []
    for x0, x1, y0, y1 in [deck] + list(wheels):
        pts += [(x0, y0), (x0, y1), (x1, y0), (x1, y1)]
    return np.array(pts, float)


def classify(v, w, track=TRACK, w_min=0.05, arc_max=0.6, mode='inside_wheel'):
    """('straight', None) or ('turn', pivot_y).

    A command is a TURN when it rotates noticeably and its turning radius is
    tight (|v/w| < arc_max). Gentle arcs sweep little more than the body itself
    and count as driving.

    mode 'inside_wheel'  the body pivots on the inside wheel (what this rover is
                         observed to do), even for a pure spin command;
         'kinematic'     the ideal diff-drive centre of rotation, y = v / w;
         'centre'        spins about base_link.
    """
    if abs(w) < w_min:
        return 'straight', None
    radius = v / w                                  # signed: + = centre on the left
    if abs(radius) >= arc_max:
        return 'straight', None
    if mode == 'kinematic':
        return 'turn', radius
    if mode == 'centre':
        return 'turn', 0.0
    # Inside wheel: on the side the rover turns towards. For a pure spin (v ~ 0)
    # that is the sign of w; when reversing round an arc it is the sign of v/w.
    side = math.copysign(1.0, radius if abs(v) > 0.02 else w)
    return 'turn', side * track / 2.0


def swept_radius(pivot_y, outline=None, pad=0.05, r_min=0.60):
    """Radius about (0, pivot_y) that the body sweeps, plus pad, at least r_min."""
    o = outline_points() if outline is None else outline
    far = float(np.max(np.hypot(o[:, 0], o[:, 1] - pivot_y)))
    return max(r_min, far + pad)


def outside_body(pts, deck=DECK, wheels=WHEELS, margin=0.03):
    """Drop points on or inside the rover's own outline: those are self-hits
    (corner bumpers, the mast) or something already touching it."""
    p = np.asarray(pts, float).reshape(-1, 2)
    keep = np.ones(len(p), bool)
    for x0, x1, y0, y1 in [deck] + list(wheels):
        inside = ((p[:, 0] >= x0 - margin) & (p[:, 0] <= x1 + margin) &
                  (p[:, 1] >= y0 - margin) & (p[:, 1] <= y1 + margin))
        keep &= ~inside
    return p[keep]


def check_turn(pts, pivot_y, radius, margin=0.03):
    """Is the swept circle clear? Returns (clear, n_inside, nearest_from_pivot)."""
    p = outside_body(pts, margin=margin)
    if len(p) == 0:
        return True, 0, None
    d = np.hypot(p[:, 0], p[:, 1] - pivot_y)
    inside = d <= radius
    return (not inside.any()), int(inside.sum()), float(d.min())


def circle_polygon(cx, cy, r, n=24):
    """A polygon around a circle (vertices on a slightly larger circle, so the
    polygon contains the circle). For display."""
    rr = r / math.cos(math.pi / n)
    return [(cx + rr * math.cos(2 * math.pi * k / n), cy + rr * math.sin(2 * math.pi * k / n))
            for k in range(n)]
