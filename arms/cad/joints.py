"""Shoulder and elbow: two servos back to back in one housing, outer cheeks, and clamps for the aluminium tubes.

Joint frame: origin on the joint axis, y = axis. Housings are drawn with the servo tails along -z; the elbow housing
is turned so that they point up, away from the folding forearm.
"""
from build123d import Axis, Part, Pos, Rot, chamfer

from .common import *

OFFSET = 21.9                            # servo centre from the middle plane
PLATE = (OFFSET + FRONT, 2.0)            # retainer plate: inner face, thickness
FACE = OFFSET + HORN                     # horn face
CHEEK_IN, CHEEK_T = FACE + 1.6, 5.0
CHEEK_OUT = CHEEK_IN + CHEEK_T
HX, HZ0, HZ1 = 21.0, SX0 - GAP, SX1 + GAP      # housing half width along x, pocket bottom and top
WALL = 6.0
BLOCK = (76.0, 108.0)                    # cross block, from the joint axis
BLOCK_W, BLOCK_H = 2 * CHEEK_IN - 0.4, 34.0
SPRING_PIN = 92.0                        # where the spring hooks on, along the cheek
PAIR = [Pos(0, s * OFFSET, 0) * Rot(s * -90, 0, 0) * Rot(0, 0, s * -90) for s in (1, -1)]    # tails along -z


def pair_servos() -> list[Part]:
    return [p * servo() for p in PAIR]


def _retainer_points():
    return [(x, z) for x in (-17.0, 17.0) for z in (HZ0 + 3, HZ0 + 22, HZ1 - 2)]


def pair_housing(base: float | None = None, tube: float | None = None) -> Part:
    """base: height of the mounting face below the axis (shoulder). tube: tube diameter, clamp along -x (elbow)."""
    y = PLATE[0]
    z0 = -base if base else HZ0 - WALL
    h = box(-HX, HX, -y, y, z0, HZ1 + WALL)
    px = SY + GAP
    web = OFFSET + REAR                                    # half thickness of the middle web
    for s in (1, -1):
        a, b = sorted((s * web, s * (y + 1)))
        h -= box(-px, px, a, b, HZ0, HZ1)
        h -= rod(2 * HORN_R + 1.4, (0, web - 1, 0), 5, "y") if s > 0 else rod(2 * HORN_R + 1.4, (0, -web - 4, 0), 5, "y")
    h -= box(-10.5, 10.5, -web - 1, web + 1, -21, -8)       # window: the plugs of the two servos meet here
    for s in (1, -1):                                       # cable exits through the -x wall
        h -= box(-HX - 1, -px + 1, *sorted((s * 2.5, s * 12)), -20, -10)
    for x, z in _retainer_points():
        h -= rod(M3_INSERT, (x, -y - 1, z), 8, "y") + rod(M3_INSERT, (x, y - 7, z), 8, "y")
    if base:
        h -= rod(19, (0, 0, z0 - 1), 200)                   # long key to the horn screws, and later the cables
        for x, yy in BASE_BOLTS:
            h -= rod(M3_CLEAR, (x, yy, z0 - 1), 20) + rod(6.5, (x, yy, HZ0 - 1.0), 20 if abs(yy) > web + 3 else 2)
        for s in (1, -1):                                   # feet for the spring masts
            a, b = sorted((s * y, s * (CHEEK_OUT + 1.5)))
            h += box(-HX, HX, a, b, z0, z0 + 8) - box(-HX - 1, HX + 1, *sorted((s * y, s * (y + 2.3))), HZ0 - 3.3, 0)
            for x in (-14, 14):
                h -= rod(M4_INSERT, (x, s * (CHEEK_OUT + 2), z0 + 4), 9, "y") if s < 0 else \
                    rod(M4_INSERT, (x, CHEEK_OUT + 1.5 - 9, z0 + 4), 9.5, "y")
    if tube:
        r = BLOCK_H / 2
        h += box(-60, -HX, -21, 21, -r, r)
        h -= rod(tube + 2 * 0.15, (-61, 0, 0), 61 - px - 2.5, "x")
        h -= box(-61, -HX - 1, -22, 0, -1, 1)               # clamp slit
        for x in (-51, -31):
            h -= rod(M4_CLEAR, (x, -17, -r - 1), 2 * r + 2) + rod(7.6, (x, -17, r - 4), 5) + _nut4((x, -17, -r - .01))
        h -= rod(M4_CLEAR, (-41, 0, -r - 1), 2 * r + 2)     # bolt through the tube: it cannot turn or pull out
    return h


def _nut4(p) -> Part:
    from build123d import RegularPolygon, extrude
    return Pos(*p) * extrude(RegularPolygon(7.3 / 2, 6, major_radius=False), 3.4)


BASE_BOLTS = [(x, y) for x in (-9.0, 9.0) for y in (-16.5, 16.5)]


def retainer() -> Part:
    """Flat plate, screwed to the servo's front face and then to the housing. Drawn in the servo frame, two per joint."""
    p = box(HZ0 - 3, HZ1 + WALL - 1.5, -HX, HX, FRONT, FRONT + PLATE[1])
    p -= rod(2 * HORN_R + 1.4, (0, 0, 10), 20)
    for x, y in SCREWS:
        p -= rod(M2_CLEAR, (x, y, 10), 20)
    for x, z in _retainer_points():
        p -= rod(M3_CLEAR, (z, x, 10), 20) + csk(3, (z, x, FRONT + PLATE[1]), 1.7)
    return p


BEARING = (8.0, 16.0, 5.0)               # 688-2RS
RECESS = 11.0                            # blank: z of the floor below the rotor disc; the bearing sits under it


def blank() -> Part:
    """Takes the place of the second elbow servo, same outline and screws. Servo frame. A bearing carries the other cheek."""
    b = box(SX0 + 0.2, SX1, -SY, SY, -SZ, FRONT)
    b -= rod(2 * HORN_R + 1.0, (0, 0, RECESS), 10) + rod(BEARING[1] + 0.1, (0, 0, RECESS - BEARING[2]), 10) + rod(12, (0, 0, -20), 40)
    b -= box(SX0 + 4, -14.0, -SY + 4, SY - 4, -SZ - 1, FRONT - 8)                      # less weight
    for x, y in SCREWS:
        b -= rod(1.7, (x, y, FRONT - 7), 8)
    return b


def blank_rotor() -> Part:
    """Turns in the blank's bearing and looks like a servo horn to the cheek. An M3 x 12 screw and washer hold it from behind."""
    r = rod(2 * HORN_R, (0, 0, RECESS + 0.5), HORN - RECESS - 0.5) + rod(11, (0, 0, RECESS), 0.5)
    r += rod(BEARING[0] - 0.05, (0, 0, RECESS - BEARING[2] + 0.3), BEARING[2])
    return r - horn_holes(RECESS - 1, HORN + 1, d=2.5) - rod(2.5, (0, 0, 0), 30)


def cheek() -> Part:
    """Side plate from a horn to the cross block. Four identical ones. Joint frame, left side."""
    y0 = CHEEK_IN
    p = rod(32, (0, y0, 0), CHEEK_T, "y") + box(0, BLOCK[1], y0, y0 + CHEEK_T, -15, 15)
    p += rod(2 * HORN_R, (0, FACE, 0), 2, "y")
    k = HORN_PCD * 2 ** -0.5
    for a in (1, -1):
        for b in (1, -1):
            p -= rod(M3_CLEAR, (a * k, FACE - 1, b * k), 20, "y")
    p -= rod(6.5, (0, FACE - 1, 0), 20, "y")
    for x in (82, 102):
        for z in (-9, 9):
            p -= rod(M4_CLEAR, (x, y0 - 1, z), 20, "y")
    p -= rod(M4_CLEAR, (SPRING_PIN, y0 - 1, 0), 20, "y")
    return p


def cross_block(tube: float) -> Part:
    """Joins the two cheeks and clamps the tube."""
    w, r, (x0, x1) = BLOCK_W / 2, BLOCK_H / 2, BLOCK
    b = box(x0, x1, -w, w, -r, r)
    b -= rod(tube + 0.3, (x0 + 3, 0, 0), x1 - x0, "x") + rod(tube - 5, (x0 - 1, 0, 0), 10, "x")
    b -= box(x0 + 3, x1 + 1, -24, 0, -1, 1) + box(x0 + 3, x1 + 1, -24, -22, -r - 1, 3)
    for x in (85, 101):
        b -= rod(M4_CLEAR, (x, -18, -r - 1), 2 * r + 2) + rod(7.6, (x, -18, r - 4), 5) + _nut4((x, -18, -r - .01))
    b -= rod(M4_CLEAR, (93, 0, -r - 1), 2 * r + 2)
    for s in (1, -1):
        for x in (82, 102):
            for z in (-9, 9):
                b -= rod(M4_INSERT, (x, w - 9 if s > 0 else -w - 1, z), 10, "y")
        b -= rod(M4_INSERT, (SPRING_PIN, w - 9 if s > 0 else -w - 1, 0), 10, "y")
        b -= box(x0 - 1, x1 + 1, *sorted((s * 27, s * 32)), -r + 6, r - 6)      # less weight
    return b


def spring_mast(base: float, top: float) -> Part:
    """Outside each cheek: holds the upper end of a balance spring above the shoulder. Left side; mirror for the right."""
    y0 = CHEEK_OUT + 1.5
    m = box(-HX, HX, y0, y0 + 7, -base, -base + 10) + box(-10, 10, y0, y0 + 7, -base, top + 8)
    for x in (-14, 14):
        m -= rod(M4_CLEAR, (x, y0 - 1, -base + 4), 20, "y")
    for z in (top - 20, top - 10, top):
        m -= rod(M4_CLEAR, (0, y0 - 1, z), 20, "y")          # three heights, to tune the lift
    return m
