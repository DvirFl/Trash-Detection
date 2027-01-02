"""Where the field arm works: the cart, the ground area, the butt tin and the pick-and-drop paths.

Turret frame: origin on the deck above the turret, x forward, y left, z up. Lengths in mm unless a name ends in _M.
"""
from dataclasses import replace

import numpy as np

from rover_arms import ik
from rover_arms.analysis import interp
from rover_arms.design import BY_NAME, GRIPPERS

from .assembly import FORE, UPPER
from .common import *

DECK = 356.0                                     # deck top above the ground
EDGE, MIDDLE = 70.0, -90.0                       # front edge ahead of the turret; cart's middle line to its right
REACH = {"needle": 445.0, "tweezer": 445.0, "rake": 370.0}         # the longer, heavier rake works closer in, to spare the shoulder
AREA = ((200.0, 350.0), (-115.0, 270.0))         # ground area of the left arm: 130 to 280 mm ahead of the cart
TURN_MIN = -18.0                                 # deg: turning further right hits the camera mast. The near right
                                                 # corner belongs to the other arm
_FL = BY_NAME["fl"]
TURRET = (np.radians(TURN_MIN - 1), np.radians(200))
ARM = replace(_FL, mount=(0.0, 0.0, 0.0), upper=UPPER / 1000, fore=FORE / 1000,
              links=(replace(_FL.links[0], range=TURRET), *_FL.links[1:]))
TOOL = {"needle": replace(GRIPPERS["tweezer_fl"], reach=0.103), "tweezer": GRIPPERS["tweezer_fl"], "rake": replace(GRIPPERS["tweezer_fl"], reach=0.143)}    # coupling to grasp point, m
OPEN = {"needle": 7.5, "tweezer": 14.0, "rake": 45.0}
REST = {"upper": np.radians(-80), "fore": np.radians(150), "wrist": 0.0, "roll": 0.0}
TIN = ((112.0, 0.0, -92.0), (70.0, 82.0, 120.0), 1.6)      # straight ahead of the turret: centre, inner size, wall
CANS = ((-360.0, -90.0, -24.0), (200.0, 400.0, 150.0), 2.0)   # open box for cans on the cart's rear shelf
DROP = 40.0                                      # the rake lets go this far ahead of the can box's middle, closer to the arm
MAST = (35.0, MIDDLE, 40.0)                      # camera mast: x, y, width


def cart() -> dict:
    """The cart around the arm, simplified from base/cart/cart.py."""
    wheels = Part()
    for side in (1, -1):
        y = sorted((MIDDLE + side * 311, MIDDLE + side * 361))
        wheels += Pos(-30, y[0], 100 - DECK) * Rot(-90, 0, 0) * Cylinder(100, 50, align=(C, C, LO))
    x, y, w = MAST
    hole = box(SX0 - 6, SX1 + 6, -SY - 6, SY + 6, -40, 1)
    return {"cart_deck": box(EDGE - 317, EDGE, MIDDLE - 267, MIDDLE + 267, -17, 0) - hole,
            "cart_rib": box(EDGE - 17, EDGE, MIDDLE - 250, MIDDLE + 250, -137, -17),
            "cart_walls": box(-300, EDGE, MIDDLE + 250, MIDDLE + 267, -236, -17) + box(-300, EDGE, MIDDLE - 267, MIDDLE - 250, -236, -17),
            "cart_wheels": wheels,
            "cart_mast": box(x - w / 2, x + w / 2, y - w / 2, y + w / 2, 0, 400)}


def _open_box(spec) -> Part:
    (x, y, z), (a, b, h), w = spec
    o = (x - a / 2, x + a / 2, y - b / 2, y + b / 2)
    return box(o[0] - w, o[1] + w, o[2] - w, o[3] + w, z - h / 2 - w, z + h / 2) - box(*o, z - h / 2, z + h / 2 + 1)


def tin() -> Part:
    """Butt tin, screwed to the front rib of the cart."""
    (x, y, z), (a, _, _), w = TIN
    return _open_box(TIN) - sum((rod(4.5, (x - a / 2 - 5, y + dy, z + 15), 10, "x") for dy in (-25, 25)), Part())


def can_box() -> Part:
    return _open_box(CANS)


def solve(x, y, z, pitch=np.pi / 2, roll=0.0, hand="needle") -> dict:
    q = ik.solve(ARM, (x / 1000, y / 1000, z / 1000), pitch, roll, TOOL[hand])
    return {k.split("_")[1]: v for k, v in q.items()}


def path(x, y, roll=0.0, hand="needle") -> list[dict]:
    """Rest, pick at the ground, drop in the tin (tweezer) or in the can box behind (rake), rest."""
    go = lambda *p, **k: solve(*p, hand=hand, **k)  # noqa: E731
    pick, above = go(x, y, 4 - DECK, roll=roll), go(x, y, 80 - DECK, roll=roll)
    (tx, ty, tz), (_, _, h), _ = TIN if hand != "rake" else CANS
    rel = go(tx if hand != "rake" else tx + DROP, ty if hand != "rake" else 0.0, tz + h / 2 + (30 if hand != "rake" else 45))
    high = {"upper": np.radians(-70), "fore": np.radians(135), "wrist": np.radians(25), "roll": 0.0}
    at = lambda q, pose=high: pose | {"turret": q["turret"]}  # noqa: E731
    if hand != "rake":
        return [REST | {"turret": 0.0}, at(above), above, pick, above, at(above), at(rel), rel, at(rel), REST | {"turret": 0.0}]
    over = {"upper": np.radians(-90), "fore": np.radians(90), "wrist": np.radians(90), "roll": 0.0}   # clears deck and box
    fold = {"upper": np.radians(-75), "fore": np.radians(125), "wrist": np.radians(20), "roll": 0.0}   # close in, to spare the shoulder
    start = over | {"turret": 0.0}
    return [start, at(above, over), at(above, fold), above, pick, above, at(above, fold), at(above, over), at(rel, over), rel, at(rel, over), start]


def field_paths(nx=3, ny=4, step=0.06, roll=0.0, hand="needle"):
    for x in np.linspace(*AREA[0], nx):
        for y in np.linspace(max(AREA[1][0], x * np.tan(np.radians(TURN_MIN))), AREA[1][1], ny):
            k = min(1.0, REACH[hand] / np.hypot(x, y))                # pull the far corners in
            for q in interp(path(x * k, y * k, roll, hand), step):
                yield (round(x), round(y)), q
