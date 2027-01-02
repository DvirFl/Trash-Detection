"""Rake hand for cans, cups, cartons, bags and bottles: two small rakes that close under the item.

One servo turns the left jaw; a pair of gears turns the right jaw the other way. Five spring wires per jaw pass between those
of the other. Shape from the simulated comb gripper. Tool frame as in hand.py, jaws drawn closed.
"""
from math import atan2, degrees, hypot

from build123d import Polyline, extrude, make_face

from .common import *
from .hand import BACK, camera_holder, gear, mount

PX, PY = 34.0, 12.0                      # jaw pivots: x, +-y
SERVO = Pos(PX, PY, 0)                   # horn up (+z), tail towards the arm
M, TEETH, LASH = 1.5, 16, 0.2
GEAR = (HORN + 1.5, HORN + 7.5)          # z of the gears
ARM_T = 4.0
TOP = (GEAR[1], GEAR[1] + ARM_T)
PUCK = 8.0
BOT = (IDLER - PUCK - ARM_T, IDLER - PUCK)
OPEN = 45.0                              # deg per jaw
SHELL = ((16.0, 29.0), (45.0, 40.0), (100.0, 20.5), (107.0, 18.0))      # middle line of the left jaw: x from the pivot, y
WIRE_D, WIRE_PITCH, FOOT = 1.6, 11.0, (112.0, -12.0)       # wire diameter, spacing, tip: x from the pivot, y
TIP = (PX + FOOT[0], 0.0, 0.0)
MID = (TOP[1] + BOT[0]) / 2              # middle of the jaw width


def _shell(z0, z1) -> Part:
    pts = list(SHELL)
    out = [(x + 1.2, y + 3.2) for x, y in pts]
    return Pos(PX, 0, z0) * extrude(make_face(Polyline(*pts, *reversed(out), close=True)), z1 - z0)


def _side(z0, z1) -> Part:
    """Side plate from the pivot to the shell."""
    web = [(-4, PY - 9), (10, PY - 7), (60, 32), (47, 41), (16, 32), (-6, PY + 9)]
    return Pos(PX, 0, z0) * extrude(make_face(Polyline(*web, close=True)), z1 - z0) + rod(22, (PX, PY, z0), z1 - z0)


def _wire_z(left: bool) -> list:
    shift = WIRE_PITCH / 4 * (1 if left else -1)
    return [MID + shift + (k - 2) * WIRE_PITCH for k in range(5)]


def _jaw(left: bool) -> Part:
    """Drawn on the left (+y); the right one is mirrored afterwards by a half turn about x, so its z values are flipped."""
    f = (lambda z: z) if left else (lambda z: -z)
    top, bot, gr = (tuple(sorted(map(f, v))) for v in (TOP, BOT, GEAR))
    lo, hi = min(top + bot), max(top + bot)
    j = _shell(lo, hi) + _side(*top) + _side(*bot)
    j += Pos(PX + 104, 19.2, (lo + hi) / 2) * Rot(0, 0, -20) * Box(16, 6.5, hi - lo)      # heel that holds the wires
    g = Pos(PX, PY, gr[0]) * Rot(0, 0, 90 if left else 90 + 180 / TEETH) * gear(M, TEETH, gr[1] - gr[0], LASH)
    j += g
    if left:
        j += rod(2 * HORN_R - 0.5, (PX, PY, HORN), GEAR[0] - HORN)
        j -= Pos(PX, PY, 0) * (horn_holes(0, 60) + rod(6.5, (0, 0, 0), 60) + horn_holes(-60, 0))
        j -= Pos(PX, PY, 0) * horn_holes(HORN + 7, 60, d=6.3)
    else:
        j -= rod(4.1, (PX, PY, -60), 120)
    for z in map(f, _wire_z(left)):
        j -= Pos(PX + 104, 19.2, z) * Rot(0, 0, -20) * rod(WIRE_D + 0.1, (-20, 0, 0), 40, "x")
    return j


def jaw_left() -> Part:
    return _jaw(True)


def jaw_right() -> Part:
    return Rot(180, 0, 0) * _jaw(False)


def wires(left: bool) -> Part:
    """Ten bent wires: 14 mm in the heel, then a foot of about 30 mm."""
    s, w = (1 if left else -1), Part()
    x0, y0 = PX + 113.4, 15.8
    for z in _wire_z(left):
        leg = Pos(PX + 104, 19.2, 0) * Rot(0, 0, -20) * rod(WIRE_D, (-6, 0, 0), 16, "x")
        dx, dy = PX + FOOT[0] + 1.5 - x0, FOOT[1] - y0
        foot = Pos(x0, y0, 0) * Rot(0, 0, degrees(atan2(dy, dx))) * rod(WIRE_D, (0, 0, 0), hypot(dx, dy), "x")
        part = Pos(0, 0, z) * (leg + foot) if left else Pos(0, 0, z) * Rot(180, 0, 0) * (leg + foot)
        w += part
    return w


def frame() -> Part:
    """Base plate, servo holder and pivots of the right jaw in one piece."""
    x1 = PX + 9
    f = mount(box(BACK, BACK + 8, -24, 27, -24, 20))
    f += box(BACK, x1, -22, PY + SY + 2.5, FRONT, FRONT + 2.4)                       # plate on the servo's front
    f += box(BACK, x1, -22, -4, -24, -20.5)                                          # lower pivot plate
    f += box(BACK, x1 - 14, -6, -1.6, -24, FRONT) + box(BACK, x1, -22, -19.5, -24, FRONT + 2.4)
    f -= rod(2 * HORN_R + 1.4, (PX, PY, 0), 40)
    f -= SERVO * box(SX0 - GAP, SX1 + GAP, -SY - GAP, SY + GAP, -SZ - 30, FRONT)
    for x, y in SCREWS:
        f -= rod(M2_CLEAR, (PX + x, PY + y, 0), 40) + rod(5, (PX + x, PY + y, FRONT + 1.4), 9)
    f -= rod(4.0, (PX, -PY, -60), 120)                                               # M4 cut into the plastic, or a 4 mm pin
    room = SERVO * box(SX0 - GAP, SX1 + GAP, -SY - GAP, SY + GAP, -SZ - 30, FRONT)
    return f + (camera_holder(TIP, 0.0) - room)                # aimed at the tips


def pivots() -> Part:
    return rod(4, (PX, -PY, TOP[1] - 22), 24) + rod(4, (PX, -PY, BOT[0] - 2), 14)


def puck() -> Part:
    return Pos(PX, PY, 0) * (rod(18, (0, 0, IDLER - PUCK), PUCK) - horn_holes(-60, 0))
