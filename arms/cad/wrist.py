"""Wrist pitch and roll. Frame of the wrist joint: origin on its axis, x along the tool, y = axis."""
from .common import *

SERVO = Rot(-90, 0, 0)                   # horn towards +y, tail along -x (towards the elbow)
IN_L = HORN + 1.6                        # inner face of the yoke, horn side
SPACER = 8.0                             # puck between the rear idler and the yoke
IN_R = IDLER - SPACER
T = 4.0
ROLL_X = 44.0                            # centre of the roll servo
ROLL = Pos(ROLL_X, 0, 0) * Rot(0, 90, 0) * Rot(0, 0, 0)      # horn along +x, tail up (+z)
ROLL_FACE = ROLL_X + HORN


def servo_in_forearm(tube: float) -> Part:
    """Holds the wrist servo at the end of the forearm tube."""
    x0, x1, z = SX0 - GAP, SX1 + GAP, SY + GAP
    f = box(x0 - 36, x1 + 3, -SZ - 0.1, FRONT, -z - 3, z + 3)
    f -= box(x0, x1, -SZ - 1, FRONT + 1, -z, z)
    f += box(x0 - 1, x0 + 4.5, -SZ - 3, -SZ - 0.1, -z - 3, z + 3)           # ledge behind the servo's tail
    f += box(x0 - 36, x0, -17, FRONT, -19, 19)
    f -= rod(tube + 0.3, (x0 - 37, 0, 0), 34, "x")
    f -= box(x0 - 37, x0 - 3, -1, 1, 0, 20)
    for x in (x0 - 29, x0 - 10):
        f -= rod(M4_CLEAR, (x, -18, 13.6), 40, "y") + rod(7.6, (x, FRONT - 3, 13.6), 5, "y") + \
            Pos(x, -17.01, 13.6) * Rot(-90, 0, 0) * box(-3.65, 3.65, -3.65, 4, 0, 3.4)
    f -= rod(M4_CLEAR, (x0 - 19.5, -18, 0), 40, "y")
    for x, y in _plate_bolts():
        f -= rod(2.5, (x, FRONT - 9, y), 10, "y")                          # M3 cut straight into the plastic
    return f


def _plate_bolts():
    return [(x, y) for x in (SX0 - 3.3,) for y in (-9.5, 9.5)]


def retainer() -> Part:
    """Front plate for the wrist servo, in the wrist frame."""
    p = box(SX0 - 7, -5.9, FRONT, FRONT + 2, -SY - 3, SY + 3) - rod(2 * HORN_R + 1.4, (0, 0, 0), 40, "y")
    for x, y in SCREWS:
        p -= rod(M2_CLEAR, (x, 0, y), 40, "y")
    for x, y in _plate_bolts():
        p -= rod(M3_CLEAR, (x, 0, y), 40, "y") + csk(3, (x, FRONT + 2, y), 1.7, "y")
    return p


def puck() -> Part:
    k = HORN_PCD * 2 ** -0.5
    p = rod(18, (0, IN_R, 0), SPACER, "y")
    for a in (1, -1):
        for b in (1, -1):
            p -= rod(M3_CLEAR, (a * k, -40, b * k), 40, "y")
    return p


def yoke() -> Part:
    """Turns on the wrist servo and carries the roll servo between its two sides."""
    k = HORN_PCD * 2 ** -0.5
    x0, x1 = ROLL_X - SZ - 0.1, ROLL_X + FRONT
    top, bot = -SX0 + GAP + 4, -SX1 - GAP - 4                     # roll servo's tail points up
    y = Part()
    for a, b in ((IN_L, IN_L + T), (IN_R - T, IN_R)):
        y += rod(24, (0, a, 0), T, "y") + box(0, x1, a, b, -12, 12)
    y += rod(2 * HORN_R, (0, HORN, 0), 2, "y")
    y += box(x0, x1, IN_R - T, IN_L + T, bot, top)
    y -= box(x0 - 1, x1 + 1, -SY - GAP, SY + GAP, -SX1 - GAP, -SX0 + GAP)
    y += box(x0 - 3, x0, IN_R - T, IN_L + T, -SX0 - 5, top) + box(x0 - 3, x0, IN_R - T, -SY - GAP + 1.5, bot, top)
    for a in (1, -1):
        for b in (1, -1):
            y -= rod(M3_CLEAR, (a * k, -40, b * k), 80, "y")
    for yy, z in ROLL_BOLTS:
        y -= rod(M3_INSERT, (x1 - 8, yy, z), 9, "x")
    return y


ROLL_BOLTS = [(17.0, -8.0), (17.0, 33.0), (-20.0, -8.0), (-20.0, 33.0)]


def roll_retainer() -> Part:
    x = ROLL_X + FRONT
    p = box(x, x + 2, IN_R, IN_L + 2, -SX1 - GAP - 3, -SX0 + GAP + 3) - rod(2 * HORN_R + 1.4, (x - 1, 0, 0), 5, "x")
    for a, b in SCREWS:
        p -= rod(M2_CLEAR, (x - 1, b, -a), 5, "x")
    for yy, z in ROLL_BOLTS:
        p -= rod(M3_CLEAR, (x - 1, yy, z), 5, "x") + csk(3, (x + 2, yy, z), 1.7, "x")
    return p
