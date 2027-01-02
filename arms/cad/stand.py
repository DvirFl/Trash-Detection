"""Free-standing bench for the arm: puts the turret at the same height above the floor as the rover's deck does.

Plywood, 18 mm. The board runs under the test area, so the arm's own weight cannot tip it over.
"""
from .common import *

T = 18.0
DECK = 355.7                             # rover deck above the ground
BOARD = (1000.0, 600.0)                  # its top face is the test ground
TOWER = (180.0, 180.0)                   # outside length (x), width (y)
TOWER_X = (-130.0, 50.0)
TIN = ((98.0, -90.0, -92.0), (90.0, 82.0, 120.0), 1.6)      # centre in the turret frame, inner size, wall: as on the rover
TOP_HOLE = (SX0 - 6, SX1 + 6, -SY - 6, SY + 6)
REAR = 300.0                             # from the board's rear edge to the turret axis
H = DECK - T                             # height of the upright panels


def panels() -> dict:
    """Name: (length, width, thickness, count)."""
    return {"board": (*BOARD, T, 1), "side": (H, TOWER[0], T, 2), "back": (H, TOWER[1] - 2 * T, T, 1), "top": (*TOWER, T, 1)}


def assembly(board=True) -> Part:
    """In the turret frame: deck face at z = 0."""
    x0, x1, w = *TOWER_X, TOWER[1] / 2
    s = box(-REAR, BOARD[0] - REAR, -BOARD[1] / 2, BOARD[1] / 2, -DECK - T, -DECK)
    s += top() + box(x0, x0 + T, -w + T, w - T, -DECK, -T)
    for k in (1, -1):
        s += box(x0, x1, *sorted((k * (w - T), k * w)), -DECK, -T)
    return s if board else s - box(-900, 900, -900, 900, -DECK - T - 1, -DECK)


def top() -> Part:
    from .turret import BOLTS
    t = box(*TOWER_X, -TOWER[1] / 2, TOWER[1] / 2, -T, 0) - box(*TOP_HOLE, -T - 1, 1)
    for x, y in BOLTS:
        t -= rod(4.5, (x, y, -T - 1), T + 2)
    return t


def tin() -> Part:
    """Butt tin. Two screws through its back hold it to the front edge of the tower's side panel."""
    (x, y, z), (a, b, h), w = TIN
    o = [x - a / 2, x + a / 2, y - b / 2, y + b / 2]
    t = box(o[0] - w, o[1] + w, o[2] - w, o[3] + w, z - h / 2 - w, z + h / 2) - box(*o, z - h / 2, z + h / 2 + 1)
    for dz in (-35, 35):
        t -= rod(4.5, (o[0] - 5, -81, z + dz), 10, "x")
    return t
