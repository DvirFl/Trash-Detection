"""Needle hand with a V guide, from the arm thread's numbers of 1 January 2027. To be replaced by its own model."""
from __future__ import annotations

from dataclasses import replace
from math import atan2, cos, hypot, sin

import mujoco

FOOT_BELOW, FOOT = .0055, (.003, .005, .020)     # foot face above the crossing point; foot thickness, width, length
GUIDE_AT, GUIDE_T, GUIDE_H = .011, .0025, .0065  # V plates: distance from the centre, thickness, depth below the foot
REACH = .178                                     # wrist pitch axis to the crossing point


def needle_v(n: str, design, grippers):
    """The arms package's needle gripper with a wider foot. add_guide adds two inverted V plates that centre the butt."""
    g, Geom = grippers.needle(n), grippers.Geom
    face = REACH - FOOT_BELOW - design.ROLL_X - design.FACE_X       # coupling to foot face
    x = face - .010                                                 # the same in the float frame
    base, slide, a, b = g.links
    geoms = [slide.geoms[0], Geom("box", (x - .036 - FOOT[0], .005, .012), ((x - FOOT[0] + .036) / 2, 0, 0)),
             Geom("box", FOOT, (x - FOOT[0] / 2, 0, 0))]
    move = lambda l: replace(l, pos=(x, *l.pos[1:]))  # noqa: E731
    return replace(g, links=(base, replace(slide, geoms=tuple(geoms), range=(0.0, .014)), move(a), move(b)), reach=face, tip=face)


def add_guide(spec, n: str, design, out: float = GUIDE_H) -> None:
    """The V plates. Each flank goes GUIDE_H down and `out` sideways from the foot's edge, so the opening is 5 mm + 2 * out."""
    x, half, t = REACH - FOOT_BELOW - design.ROLL_X - design.FACE_X - .010, FOOT[1] / 2, .0015
    turn = atan2(out, GUIDE_H)
    for i, z in enumerate((GUIDE_AT, -GUIDE_AT)):
        for s, side in ((1, "l"), (-1, "r")):
            spec.body(f"{n}_float").add_geom(
                name=f"{n}_guide_{i}{side}", type=mujoco.mjtGeom.mjGEOM_BOX, size=[hypot(GUIDE_H, out) / 2, t / 2, GUIDE_T / 2], mass=.001,
                pos=[x + GUIDE_H / 2 - sin(turn) * t / 2, s * (half + out / 2 + cos(turn) * t / 2), z],
                quat=[cos(turn / 2), 0, 0, s * sin(turn / 2)],
                friction=[.3, .005, .0001], rgba=[.2, .5, .8, 1])
