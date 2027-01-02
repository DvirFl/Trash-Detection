"""Needle hand for dry cigarette butts: two needles lean towards each other, meet inside the filter, and lift it.

It uses the tweezer's base, slide, servo and pinion. Only the jaws are replaced: the nose slips onto the same two guide rods.
A V-shaped guide pushes the butt to the middle and keeps the needle tips off the ground. Pulling the needles back through the
foot pushes the butt off. Tool frame as in hand.py: x along the tool, y along the butt, z across it.
"""
from math import cos, degrees, radians, sin, tan

from build123d import Polyline, extrude, make_face

from . import tweezer as Z
from .common import *

ANGLE, D = 35.0, 0.8                     # deg from the tool axis; needle diameter
DEPTH, PARK = 5.5, 2.0                   # tips below the foot when out, and behind it when in
CROSS = 103.0                            # x where the needle paths meet, needles out
FACE = CROSS - DEPTH                     # foot face
GUIDE = CROSS + 1.0                      # lower edge of the V: 1 mm beyond the tips
STROKE = DEPTH + PARK                    # crosshead travel along x
TIP = (CROSS, 0.0, 0.0)
S, CO, TA = sin(radians(ANGLE)), cos(radians(ANGLE)), tan(radians(ANGLE))
HOLDER = (22.0, 42.0)                    # from the tip, along the needle
PIN = 38.0                               # drive pin, from the tip
SQ = 5.0                                 # holder width and height
NOSE_Z = (-5.5, 3.0)                     # the crosshead runs on top, under the cover
BAR_Z = (3.2, 6.2)
RACK_Y = Z.RP


def _along(k, part, back=0.0) -> Part:
    """Moves a part drawn along +x with the needle tip at the origin to needle k (+1, -1), pulled back by `back` mm."""
    return Pos(CROSS - back * CO, k * back * S, 0) * Rot(0, 0, -k * ANGLE) * part


def needle(k, back=0.0) -> Part:
    z = 0.5 * k
    tip = Pos(-1.5, 0, z) * Rot(0, 90, 0) * Cone(D / 2, 0.05, 1.5, align=(C, C, LO))
    return _along(k, rod(D, (-36.5, 0, z), 35, "x") + tip, back)


def holder(k=1, back=0.0) -> Part:
    """Square bar that slides in the nose. The needle is glued into its front half."""
    a, b = HOLDER
    h = box(-b, -a, -SQ / 2, SQ / 2, NOSE_Z[0] + 2.5, NOSE_Z[1] - 0.2)
    h -= rod(D + 0.1, (-39, 0, 0.5 * k), 30, "x") + rod(1.7, (-PIN, 0, -4), 20)
    return _along(k, h, back)


def pin(k, back=0.0) -> Part:
    return _along(k, rod(2.0, (-PIN, 0, -1.5), 7.5), back)


def crosshead(back=0.0) -> Part:
    """Rack on the pinion's left side, and a bar whose slots push both holders."""
    x_pin, y_pin = CROSS - PIN * CO, PIN * S
    rack = Pos(Z.XP, 0, 0) * Rot(0, 0, 90) * Pos(Z.RP, 0, 0) * Z._rack(-18, 12)          # teeth face the pinion
    c = rack + box(41, 48.3, RACK_Y + 1.3, RACK_Y + 5.2, *Z.RACK)
    c += box(44, 48.3, RACK_Y + 1.3, RACK_Y + 5.2, Z.RACK[0], BAR_Z[1]) + box(44, 48.3, -4, RACK_Y + 5.2, *BAR_Z) + box(44, x_pin, -4, 4, *BAR_Z)
    c += box(x_pin - 4, x_pin + 4, -y_pin - 9, y_pin + 9, *BAR_Z)
    y = (y_pin - 1.8, y_pin + STROKE * TA + 1.8)
    for s in (1, -1):
        c -= box(x_pin - 1.1, x_pin + 1.1, *sorted((s * y[0], s * y[1])), 0, 9)
    return Pos(-back, 0, 0) * c


def nose() -> Part:
    """Body with the two slanted channels, the foot and the V guide. Slips onto the tweezer's guide rods."""
    n = box(Z.XP - 15.5, Z.XP + 15.5, -30, 30, Z.RACK[1] + 0.8, 13.5)
    n -= box(Z.XP - 16, Z.XP + 16, -5, RACK_Y + 6.2, Z.RACK[1], 7.0)                      # room above the rack
    for s in (1, -1):
        n += box(45.4, 60, *sorted((s * 19, s * 30)), NOSE_Z[0], 13.5) - box(45, 48.6, -31, 31, -9, 3.5)
    prof = [(48.6, -30), (76, -30), (FACE, -12.5), (FACE, 12.5), (76, 30), (48.6, 30)]
    n += Pos(0, 0, NOSE_Z[0]) * extrude(make_face(Polyline(*prof, close=True)), NOSE_Z[1] - NOSE_Z[0])
    n -= box(FACE - 5.5, FACE + 1, -9.5, 9.5, 2.5, 9) + box(FACE - 5.5, FACE + 1, -9.5, 9.5, -9, -2.5)   # 5 mm wide foot
    for s in (1, -1):                                                                    # V plates
        v = [(FACE - 7, -5.5), (FACE, -9.0 + 0.0), (GUIDE, -11.0), (GUIDE, -9.0), (FACE, -2.5), (FACE, 2.5), (GUIDE, 9.0),
             (GUIDE, 11.0), (FACE, 9.0), (FACE - 7, 3.0)]
        plate = extrude(make_face(Polyline(*[(x, z) for x, z in v], close=True)), 2.5)
        n += Pos(0, s * 11 + 1.25, 0) * Rot(90, 0, 0) * plate
    for k in (1, -1):
        a, b = HOLDER
        w = SQ / 2 + 0.15
        n -= _along(k, box(-b - STROKE / CO - 1, -a + 1, -w, w, NOSE_Z[0] + 2.4, 9))
        n -= _along(k, rod(D + 0.3, (-30, 0, 0.5 * k), 40, "x"))
    for x in Z.RODS_X:
        n -= rod(3.1, (x, -50, Z.ROD_Z), 100, "y")
    for x, y in COVER_BOLTS:
        n -= rod(1.7, (x, y, -3), 20)
    return n


COVER_BOLTS = [(56, 24.5), (56, -24.5), (90, 0.0)]


def cover() -> Part:
    """Keeps crosshead and holders in."""
    prof = [(49, -30), (76, -30), (88, -20), (94, -4), (94, 4), (88, 20), (76, 30), (49, 30)]
    c = Pos(0, 0, NOSE_Z[1]) * extrude(make_face(Polyline(*prof, close=True)), 5.2)
    x_pin = CROSS - PIN * CO
    c -= box(x_pin - STROKE - 5, x_pin + 5, -31.5, 31.5, 0, BAR_Z[1] + 0.3) + box(40, x_pin, -5, 5, 0, BAR_Z[1] + 0.3)
    c -= box(40, 60.2, 18.8, 31, 0, 20) + box(40, 60.2, -31, -18.8, 0, 20)
    c -= box(89, 99, 9.3, 31, 0, 20) + box(89, 99, -31, -9.3, 0, 20)
    for x, y in COVER_BOLTS[2:]:
        c -= rod(M2_CLEAR, (x, y, 0), 20)
    return c


def view_clear() -> Part:
    from .hand import view
    return view((CROSS + 30, 0, 0))                   # the last look is taken 30 mm above the butt
