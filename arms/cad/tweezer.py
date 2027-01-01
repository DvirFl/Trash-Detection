"""Tweezer for butts: one servo, two racks, spring-steel blades, and a sprung slide that forgives a low approach.

Tool frame: x along the tool with 0 at the design's coupling face, y = opening direction. Without gripper changing it
bolts straight to the roll horn, which sits at x = BACK.
"""
from math import pi, radians, tan

from build123d import Polygon, Polyline, extrude, make_face

from .common import *
from .hand import BACK, camera_holder, gear, mount

XP = 30.0                                # pinion axis
M, TEETH = 1.0, 20
RP = M * TEETH / 2
Z0 = -23.5                               # servo centre, so that its screw heads clear the racks
RACK = (-3.3, 2.7)                       # z range of pinion and racks
SERVO = Pos(XP, 0, Z0) * Rot(0, 0, 90)   # horn up, tail towards -y
TRAVEL = (0.8, 16.0)                     # each jaw, from the middle
FLOAT = 14.0
POST_Y, ROD_Z = 34.0 + 2, 8.5            # side posts; height of the jaw guide rods
RODS_X = (XP - 10.0, XP + 10.0)
JAW = (3.5, 15.5)                        # y range of a jaw carrier when closed
BLADE = (4.0, 0.9, 104.0)                # width, thickness, tip position (the design's grasp point is at 98)
FRONT_X = 48.6                           # blade seats start here, clear of the carriage
LASH = 0.12
HEAD_X = BACK + 60.3                     # underside of the slide screw heads, against the carriage at rest
SENSE_Z = 8.0                            # height of the foot sensor and its magnet


def pinion() -> Part:
    g = Pos(0, 0, RACK[0]) * gear(M, TEETH, RACK[1] - RACK[0], LASH) + rod(2 * HORN_R - 0.5, (0, 0, Z0 + HORN), RACK[0] - Z0 - HORN)
    g -= horn_holes(-20, 20, d=3.0, turn=9) + rod(6.5, (0, 0, -20), 40)  # four M3 grub screws drive it, each below a tooth
    return Pos(XP, 0, 0) * g


def _rack(y0: float, y1: float) -> Part:
    """Teeth along y, facing -x, pitch line at x = 0. A gap is centred on y = 0."""
    p, a = pi * M, tan(radians(20))
    w = p / 4 - LASH / 2
    bar = box(1.25 * M, 5.2, y0, y1, *RACK)
    for i in range(int(y0 // p) - 1, int(y1 // p) + 2):
        c = (i + 0.5) * p
        if c - p / 2 < y0 or c + p / 2 > y1:
            continue
        tooth = Polygon((1.3, c - w - 1.3 * a), (1.3, c + w + 1.3 * a), (-M, c + w - a), (-M, c - w + a), align=None)
        bar += Pos(0, 0, RACK[0]) * extrude(tooth, RACK[1] - RACK[0])
    return bar


def jaw() -> Part:
    """Left jaw, closed position (blade centre line at y = 0). The right jaw is the same part turned half a turn about
    the pinion axis, apart from its blade tongue, so print jaw(left=True) and jaw(left=False)."""
    return _jaw(True)


def jaw_right() -> Part:
    return _jaw(False)


def _jaw(left: bool) -> Part:
    y0, y1 = JAW
    b = box(XP - 15.5, XP + 15.5, y0, y1, RACK[1] + 0.8, 13.5)
    b += box(XP + RP + 1.25 * M, XP + 15.5, y0, y1, RACK[0], 5)
    rk = Pos(XP + RP, 0, 0) * _rack(-22, y1)
    b += rk
    for x in RODS_X:
        b -= rod(3.15, (x, -50, ROD_Z), 100, "y")
    if not left:
        b = Pos(XP, 0, 0) * Rot(0, 0, 180) * Pos(-XP, 0, 0) * b
    s = 1 if left else -1
    a, c = sorted((s * y0, s * (y0 + 9)))
    tongue = box(FRONT_X, 58, a, c, -9, 9) + box(XP + 15.4, FRONT_X, a, c, 3.5, 9)
    if not left:                                            # reach over the left jaw's rack
        tongue += box(XP + 9, XP + 15.5, a, c, 4.5, 13.5)
    tongue -= box(FRONT_X - 1, 59, *sorted((s * (y0 - 1), s * (y0 + 0.8))), -2.1, 2.1)      # seat for the blade
    for z in (-5.6, 5.6):
        tongue -= rod(M3_INSERT - 1.7, (53.5, a - 1, z), 20, "y")
    for x in RODS_X:
        tongue -= rod(3.15, (x, -50, ROD_Z), 100, "y")
    return b + tongue


def cover(left=True) -> Part:
    """Clamps a blade into its seat with two M3 screws."""
    c = box(FRONT_X, 58, 1.0, JAW[0], -9, 9)
    for z in (-5.6, 5.6):
        c -= rod(M3_CLEAR, (53.5, -5, z), 20, "y") + csk(3, (53.5, 1.0, z), 1.7, "y", flip=True)
    return c if left else Pos(0, 0, 0) * Rot(180, 0, 0) * c


def blade(left=True) -> Part:
    """Spring steel strip, bent in so that the tips meet first, with a 0.8 mm lip."""
    w, t, tip = BLADE
    pts = [(FRONT_X, JAW[0]), (60, JAW[0]), (tip - 8, 0.8), (tip - 0.9, 0.8), (tip - 0.9, 0.05), (tip, 0.05),
           (tip, 0.8 + t), (tip - 8, 0.8 + t), (60, JAW[0] + t - 0.1), (FRONT_X, JAW[0] + t - 0.1)]
    b = Pos(0, 0, -w / 2) * extrude(make_face(Polyline(*pts, close=True)), w)
    return b if left else Rot(180, 0, 0) * b


def pad(left=True) -> Part:
    """Rubber on the inner face of a blade tip, 0.5 mm: liquid rubber or heat-shrink tube. The simulated tweezer has it too."""
    w, _, tip = BLADE
    p = box(tip - 8, tip - 1.0, 0.3, 0.8, -w / 2, w / 2)
    return p if left else Rot(180, 0, 0) * p


def carriage() -> Part:
    """Carries the servo, the jaw rods and the slide. Moves back up to 14 mm when the tips touch the ground."""
    zf = Z0 + FRONT
    c = box(XP - 18, XP + 18, -41, 41, zf, zf + 2)
    c += box(XP - 18, XP + 18, 17, 41, zf - 4, zf) + box(XP - 18, XP + 18, -41, -37.5, zf - 8, zf)
    c += box(XP - 18, XP - 13.5, -41, 41, zf - 8, zf) + box(XP + 13.5, XP + 18, -41, 41, zf - 8, zf)
    for s in (1, -1):
        c += box(XP - 20, XP + 18, *sorted((s * 31.5, s * 41)), zf, 13.5)
    c -= rod(2 * HORN_R + 1.4, (XP, 0, -30), 60 - 30)
    for x, y in SCREWS:
        c -= rod(M2_CLEAR, (XP - y, x, -30), 40)
    for x in RODS_X:
        c -= rod(3.0, (x, -60, ROD_Z), 120, "y")
    for s in (1, -1):
        c -= rod(4.25, (-20, s * POST_Y, -1), 100, "x") + rod(8.0, (-20, s * POST_Y, -1), XP + 4 + 20, "x")
    return c - box(HEAD_X - 2.0, HEAD_X + 1, POST_Y - 2.2, POST_Y + 2.2, SENSE_Z - 1.8, 14)        # foot sensor, wires upwards


def sensor() -> Part:
    """Analogue Hall sensor (49E, 4.1 x 3.1 x 1.6 mm), glued into the carriage. It reads how far the foot is pushed back."""
    return box(HEAD_X - 1.9, HEAD_X - 0.3, POST_Y - 2.05, POST_Y + 2.05, SENSE_Z - 1.6, SENSE_Z + 1.5)


def magnet_ring() -> Part:
    """Glued on the left slide screw's head, so it stays put while the carriage moves. Holds a 5 x 2 mm magnet."""
    x = HEAD_X + 0.5
    r = box(x, x + 3.5, POST_Y - 5.5, POST_Y + 5.5, -6.5, SENSE_Z + 4)
    return r - rod(7.1, (x - 1, POST_Y, -1), 9, "x") - rod(5.1, (x - 1, POST_Y, SENSE_Z), 3.2, "x")


def magnet() -> Part:
    return rod(5, (HEAD_X + 0.6, POST_Y, SENSE_Z), 2, "x")


def base() -> Part:
    """Bolts to the roll horn, holds the two M4 x 60 slide screws and the tip camera."""
    b = mount(box(BACK, BACK + 8, -41, 41, -7.5, 7.5)) + camera_holder((BLADE[2], 0, 0))
    for a in (1, -1):
        b -= rod(4.2, (BACK - 1, a * POST_Y, -1), 20, "x")
        b -= Pos(BACK - 0.01, a * POST_Y, -1) * Rot(0, 90, 0) * box(-3.6, 3.6, -3.6, 3.6, 0, 3.4)
    return b


def slide_screws() -> Part:
    return sum((rod(4, (BACK + 0.3, s * POST_Y, -1), 60, "x") + rod(7, (HEAD_X, s * POST_Y, -1), 4, "x") for s in (1, -1)), Part())


def guide_rods() -> Part:
    return sum((rod(3, (x, -41, ROD_Z), 82, "y") for x in RODS_X), Part())
