"""The rake hand as the arm thread has drawn it (arms-field/cad/rake.py, field.py), and the cart around it with its can box.

Two small rakes turn on pivots side by side and close under the item. Five spring wires per jaw pass between those of the other.
The wires are stiff here: a 1.6 mm wire bends by about 1 mm at 7 N.
"""
from __future__ import annotations

from math import atan2, cos, hypot, radians, sin

import mujoco

MM = .001
PIVOT, PIVOT_OUT = 34 * MM, 12 * MM                                  # along the tool and to the side, from the coupling face
SHELL = ((16, 17.), (45, 28.), (100, 8.5), (107, 6.))                 # jaw's plate, from its pivot: along the tool, outwards
LEG, FOOT = (113.4, 3.8), (112., -24.)                                # the wire's bend and its end, jaws closed
WIRE, PITCH, WIDTH = 1.6, 11., 55.
OPEN, SHUT = radians(45), 0.0
REACH = PIVOT + FOOT[0] * MM                                          # coupling face to the wires, closed
CART = dict(deck=((-.247, .07), (-.357, .177), (-.017, 0)), box=((-.46, -.26), (-.29, .11), (-.099, .051)))      # from the turret's foot; box: inner
DROP = (-.320, 0., .096)                                              # where the rake lets go: wires, from the turret's foot
AREA = ((.20, .35), (-.06, .27))                                      # ground the arm works on, ahead of the turret
FAR = .37                                                             # m, no further from the turret than this


def below(q: float) -> float:
    """How far the wires reach beyond REACH with the jaws turned out by q. They swing down by 18 mm while the jaws close."""
    return (FOOT[0] * cos(q) - FOOT[1] * sin(q) - FOOT[0] + WIRE / 2) * MM


def rake(n: str, grippers):
    """The hand for the arms package. Its kind is "tines": the package then treats it like its own comb gripper."""
    G, L = grippers.Geom, grippers.Link
    links = [L(f"{n}_base", "", (0, 0, 0), .097, (
        G("box", (.010, .034, .018), (.005, 0, 0), color="steel"), G("box", (.036, .048, .044), (.026, 0, 0), color="servo")), joint="fixed")]
    for s, side in ((1, "a"), (-1, "b")):
        geoms = []
        for (x0, z0), (x1, z1) in zip(SHELL, SHELL[1:]):
            geoms.append(G("box", (hypot(x1 - x0, z1 - z0) * MM, WIDTH * MM, .0032), ((x0 + x1) / 2 * MM, 0, s * ((z0 + z1) / 2 + 1.6) * MM),
                           pitch=-s * atan2(z1 - z0, x1 - x0)))
        geoms += [G("capsule", (.003,), ends=(0, y * MM, 0, 40 * MM, y * MM, s * 26 * MM)) for y in (-25, 25)]
        for k in range(5):
            y = ((k - 2) * PITCH + s * PITCH / 4) * MM
            ends = [(104 * MM, y, s * 7 * MM), (LEG[0] * MM, y, s * LEG[1] * MM), (FOOT[0] * MM, y, s * FOOT[1] * MM)]
            geoms += [G("capsule", (WIRE / 2 * MM,), ends=(*a, *b), color="steel") for a, b in zip(ends, ends[1:])]
        links.append(L(f"{n}_jaw_{side}", f"{n}_base", (PIVOT, 0, s * PIVOT_OUT), .030, tuple(geoms), axis=(0, -s, 0), range=(SHUT, OPEN),
                       servo=grippers.STS3215 if s > 0 else None, gains=(20, .5, 1.5), mimic=() if s > 0 else (f"{n}_jaw_a", 1.0)))
    return grippers.Gripper(n, "tines", tuple(links), REACH, REACH + .0025, f"{n}_jaw_a", OPEN, SHUT,
                            lambda q: 2 * (PIVOT_OUT + (FOOT[0] * sin(q) + FOOT[1] * cos(q)) * MM), .07)


def fit_cart(spec: mujoco.MjSpec, mount) -> None:
    """The cart's deck and can box instead of the rover's body, rack and bins. The mast stays."""
    base = spec.body("base_link")
    for g in list(base.geoms):
        if g.name.split("_")[0] in ("chassis", "rack", "front", "butt", "main"):
            spec.delete(g)

    def wall(name, x, y, z):
        base.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_BOX, size=[(b - a) / 2 for a, b in (x, y, z)],
                      pos=[(a + b) / 2 + m for (a, b), m in zip((x, y, z), mount)], rgba=[.3, .5, .4, .6], mass=.1)
    wall("deck", *CART["deck"])
    (x0, x1), (y0, y1), (z0, z1) = CART["box"]
    t = .002
    wall("can_floor", (x0, x1), (y0, y1), (z0 - t, z0))
    for k, (x, y) in enumerate((((x0 - t, x0), (y0, y1)), ((x1, x1 + t), (y0, y1)), ((x0, x1), (y0 - t, y0)), ((x0, x1), (y1, y1 + t)))):
        wall(f"can_wall_{k}", x, y, (z0, z1))


def in_box(pos, mount) -> bool:
    """pos: in base_link."""
    return all(a - .005 < p - m < b + .005 for p, m, (a, b) in zip(pos, mount, (*CART["box"][:2], (CART["box"][2][0], CART["box"][2][1] + .03))))
