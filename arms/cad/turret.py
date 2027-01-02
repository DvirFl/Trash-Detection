"""Turntable: two large thin bearings carry the arm's weight and tipping load, and the servo below only turns it.

Turret frame: origin on the deck's top face, z up.
"""
from .common import *

HORN_Z = 6.0                             # horn face above the deck
SERVO = Pos(0, 0, HORN_Z - HORN)         # horn up, body through the deck
FLOOR = (HORN_Z - HORN + FRONT, 6.0)     # part of the plate that carries the servo
BORE, RACE = 50.0, 65.0                  # bearing 6810 (61810): 50 x 65 x 7
B1, B2 = (9.0, 16.0), (22.0, 29.0)
TOP = 33.0                               # mounting face for the shoulder housing
SHOULDER = 75.0
BOLTS = [(x, y) for x in (-36, 36) for y in (-36, 36)]


def plate() -> Part:
    p = box(-46, 46, -46, 46, 0, FLOOR[1]) + rod(RACE - 0.6, (0, 0, 0), B1[0])
    p -= rod(60.5, (0, 0, FLOOR[1]), 9)
    p -= box(SX0 - GAP, SX1 + GAP, -SY - GAP, SY + GAP, -1, FLOOR[0]) + rod(2 * HORN_R + 1.4, (0, 0, -1), 20)
    for x, y in SCREWS:
        p -= rod(M2_CLEAR, (x, y, -1), 20) + rod(5.2, (x, y, FLOOR[1]), 9)
    for x, y in BOLTS:
        p -= rod(M4_CLEAR, (x, y, -1), 20)
    return p


def ring() -> Part:
    r = box(-46, 46, -46, 46, FLOOR[1], 14) + rod(RACE + 10, (0, 0, FLOOR[1]), 31.5 - FLOOR[1])
    r -= rod(RACE + 0.1, (0, 0, 0), B2[1]) + rod(61, (0, 0, 0), 60)
    for x, y in BOLTS:
        r -= rod(M4_CLEAR, (x, y, 0), 60)
    return r


def spacer() -> Part:
    return rod(RACE - 0.3, (0, 0, B1[1]), B2[0] - B1[1]) - rod(61, (0, 0, 0), 60)


def rotor() -> Part:
    from .joints import BASE_BOLTS
    r = rod(BORE - 0.05, (0, 0, B1[0]), TOP - B1[0]) + rod(55, (0, 0, B2[1]), TOP - B2[1])
    r += rod(2 * HORN_R, (0, 0, HORN_Z), 4) + rod(2 * HORN_R + 6, (0, 0, B1[0]), 3)
    r -= rod(20, (0, 0, HORN_Z + 7), 60) + horn_holes(0, 40)
    for x, y in BASE_BOLTS:
        r -= rod(M3_INSERT, (x, y, TOP - 9), 10)
    for x, y in CLAMP:
        r -= rod(M3_INSERT, (x, y, B1[0] - 1), 9)
    return r


CLAMP = [(18.5, 0), (-18.5, 0), (0, 18.5), (0, -18.5)]


def clamp() -> Part:
    """Holds the rotor down: screwed on from below, it grips the lower bearing's inner race."""
    c = rod(55, (0, 0, B1[0] - 2.4), 2.4) - rod(2 * HORN_R + 1, (0, 0, 0), 20)
    for x, y in CLAMP:
        c -= rod(M3_CLEAR, (x, y, 0), 20) + csk(3, (x, y, B1[0] - 2.4), 1.7, flip=True)
    return c
