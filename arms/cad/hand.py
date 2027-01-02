"""What every hand shares: the plate that bolts to the roll horn, the tip camera's holder, and gears.

Tool frame: x along the tool, y = opening direction. The roll horn's face is at x = BACK. To swap hands, undo four M3 screws
and one servo plug.
"""
from math import acos, atan2, cos, degrees, hypot, pi, radians, sin, tan

from build123d import Polyline, extrude, make_face

from .common import *

BACK = -(75.0 - 62.7)
LENS = (17.0, 0.0, 45.0)                 # middle of the camera's front glass
BEYOND = 45.0                            # the camera points this far past the tips, along the tool
TILT = 5.0                               # deg, the holder can be set this far either way
PIVOT, LOCK = (-10.5, -9.0), (-10.5, 8.0)   # x, z of the holder's screws in the lens frame, M3 on each side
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


def _turn(target, beyond=BEYOND):
    return Pos(*LENS) * Rot(0, _aim((target[0] + beyond, *target[1:]))[0], 0)


def _tilted(target, beyond, tilt):
    """Lens frame after turning the holder about its pivot screws. tilt > 0 points nearer to the tips."""
    (x, z), t = PIVOT, _turn(target, beyond)
    return t * Pos(x, 0, z) * Rot(0, tilt, 0) * Pos(-x, 0, -z)


def camera(target, beyond=BEYOND, tilt=0.0) -> Part:
    b, t = BOARD / 2, _tilted(target, beyond, tilt)
    return t * (rod(14, (-LENS_H, 0, 0), LENS_H, "x") + box(-LENS_H - 1.6, -LENS_H, -b, b, -b, b)
                + box(-LENS_H - 1.6 - BACK_H, -LENS_H - 1.6, -b + 5, b - 5, -b + 5, b - 5))


def view(target, width=2.0) -> Part:
    """Thin rod from the lens to just before the target: must stay free."""
    return _turn(target, 0.0) * rod(width, (1, 0, 0), _aim(target)[1] - 8, "x")


def camera_frame(target=None, beyond=BEYOND, tilt=0.0) -> Part:
    """Loose frame: the board screws to its back, and four M3 screws hold it between the arms of the holder."""
    b = BOARD / 2
    c = box(-LENS_H, -LENS_H + 3, -b, b, -b, b) + box(-LENS_H, -LENS_H + 7, -b, b, -14, 13)
    c -= box(-LENS_H - 1, 0, -b + 5, b - 5, -b + 5, b - 5)
    for y in (HOLES / 2, -HOLES / 2):
        for z in (HOLES / 2, -HOLES / 2):
            c -= rod(1.7, (-LENS_H - 1, y, z), 6, "x")
    for x, z in (PIVOT, LOCK):
        c -= rod(2.5, (x, -b - 1, z), 2 * b + 2, "y")
    return c if target is None else _tilted(target, beyond, tilt) * c


def camera_holder(target, beyond=BEYOND) -> Part:
    """Two arms that grow out of the base plate. Each has a round hole, and a curved slot for TILT deg either way."""
    t, out = _turn(target, beyond), Part()
    for s in (1, -1):
        y = sorted((s * (BOARD / 2 + 0.3), s * (BOARD / 2 + 4.3)))
        arm = hull(box(BACK, BACK + 8, *y, -5, 7.5), t * box(-15.5, -5.5, *y, -14, -5)) + t * box(-15.5, -5.5, *y, -14, 13.5)
        arm -= t * rod(M3_CLEAR, (PIVOT[0], y[0] - 1, PIVOT[1]), 6, "y")
        for k in range(-5, 6):
            arm -= _tilted(target, beyond, TILT * k / 5) * rod(M3_CLEAR, (LOCK[0], y[0] - 1, LOCK[1]), 6, "y")
        out += arm
    return out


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
