"""What every hand shares: the plate that bolts to the roll horn, the tip camera's holder, and gears.

Tool frame: x along the tool, y = opening direction. The roll horn's face is at x = BACK. To swap hands, undo four M3 screws
and one servo plug.
"""
from math import acos, atan2, cos, degrees, hypot, pi, radians, sin, tan

from build123d import Polyline, extrude, make_face

from .common import *

BACK = -(75.0 - 62.7)
LENS = (17.0, 0.0, 45.0)                 # middle of the camera's front glass
BOARD, HOLES = 38.0, 34.0                # USB camera board and its screw spacing: measure yours
LENS_H, BACK_H = 14.0, 6.0               # glass in front of the board, parts behind it (estimates)


def mount(body: Part) -> Part:
    """Adds the round flange and its four horn screws to a hand's base plate."""
    b = body + rod(28, (BACK, 0, 0), 8, "x")
    k = HORN_PCD * 2 ** -0.5
    for a in (1, -1):
        for c in (1, -1):
            b -= rod(M3_CLEAR, (BACK - 1, a * k, c * k), 20, "x") + rod(6.3, (BACK + 4, a * k, c * k), 9, "x")
    return b


def _aim(target) -> tuple:
    dx, dz = target[0] - LENS[0], target[2] - LENS[2]
    return degrees(atan2(-dz, dx)), hypot(dx, dz)


def _turn(target):
    return Pos(*LENS) * Rot(0, _aim(target)[0], 0)


def camera(target) -> Part:
    b, t = BOARD / 2, _turn(target)
    return t * (rod(14, (-LENS_H, 0, 0), LENS_H, "x") + box(-LENS_H - 1.6, -LENS_H, -b, b, -b, b)
                + box(-LENS_H - 1.6 - BACK_H, -LENS_H - 1.6, -b + 5, b - 5, -b + 5, b - 5))


def view(target, width=2.0) -> Part:
    """Thin rod from the lens to just before the target: must stay free."""
    return _turn(target) * rod(width, (1, 0, 0), _aim(target)[1] - 8, "x")


def camera_holder(target) -> Part:
    """Open frame for the camera board, on two posts that grow out of the base plate."""
    b, t = BOARD / 2, _turn(target)
    x0, x1 = -LENS_H, -LENS_H + 3.0                         # the board sits behind the frame
    c = t * (box(x0, x1, -b, b, -b, b) - box(x0 - 1, x1 + 1, -b + 5, b - 5, -b + 5, b - 5))
    for s in (1, -1):
        y = sorted((s * (b - 6), s * b))
        foot, top = box(BACK, BACK + 8, *y, -5, 8), t * box(x0, x1, *y, -b, -b + 6)
        c += hull(foot, top)
    c -= t * box(x0 - 1.6 - BACK_H - 0.5, x0, -b - 0.5, b + 0.5, -b - 0.5, b + 0.5)      # room for the board
    h = HOLES / 2
    for y in (h, -h):
        for z in (h, -h):
            c -= t * rod(1.7, (x0 - 1, y, z), 6, "x")
    return c


def hull(a: Part, b: Part):
    """Slanted post between two boxes of the same width."""
    def xz(p):
        return [(v.X, v.Z) for v in p.vertices()]
    pts = sorted({(round(x, 3), round(z, 3)) for x, z in xz(a) + xz(b)})
    def half(q):
        h = []
        for r in q:
            while len(h) > 1 and (h[-1][0] - h[-2][0]) * (r[1] - h[-2][1]) - (h[-1][1] - h[-2][1]) * (r[0] - h[-2][0]) <= 0:
                h.pop()
            h.append(r)
        return h[:-1]
    ring = half(pts) + half(pts[::-1])
    bb = a.bounding_box()
    flat = make_face(Polyline(*[(x, z) for x, z in ring], close=True))
    return Pos(0, bb.max.Y, 0) * Rot(90, 0, 0) * extrude(flat, bb.max.Y - bb.min.Y)


def gear(m, teeth, width, lash) -> Part:
    """Involute spur gear, 20 deg, one tooth on the x axis."""
    rp = m * teeth / 2
    rb, ro, rr = rp * cos(radians(20)), rp + m, rp - 1.25 * m
    inv = lambda r: tan(a := acos(min(1.0, rb / r))) - a  # noqa: E731
    half = pi / (2 * teeth) - lash / 2 / rp + inv(rp)
    r0 = max(rb, rr)
    flank = [(r, half - inv(r)) for r in [r0 + (ro - r0) * i / 6 for i in range(7)]]
    pts = []
    for t in range(teeth):
        c = 2 * pi * t / teeth
        pts += [(rr, c - half)] + [(r, c - a) for r, a in flank] + [(r, c + a) for r, a in reversed(flank)] + [(rr, c + half)]
    return extrude(make_face(Polyline(*[(r * cos(a), r * sin(a)) for r, a in pts], close=True)), width)
