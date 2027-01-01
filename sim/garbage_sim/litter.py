"""Litter items. Dimensions in metres, masses in kg.

Butt mass: 0.370-0.442 g dry, about +273% when soaked (PMC8077228). Diameter and lengths, and every
other item, are typical values to be replaced with measurements.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import mujoco
import numpy as np

G = mujoco.mjtGeom
PAPER, FILTER = (.93, .92, .88, 1), (.80, .55, .28, 1)


@dataclass
class Litter:
    kind: str
    length: float               # along local x
    width: float                # the dimension the gripper must span
    height: float               # resting height
    mass: float
    friction: float
    parts: list[dict] = field(default_factory=list)   # geom kwargs in the body frame
    centre: tuple[float, float] = (0.0, 0.0)          # footprint centre in the body frame
    turn: float = 0.0                                 # footprint long axis from body x
    legs: tuple = ()                                  # bent items: (x, y, heading, thickness) in the footprint frame

    def pose(self, xpos, xmat) -> tuple[np.ndarray, float]:
        """Footprint centre (at body height) and heading of the long axis, as vision reports them."""
        R = np.reshape(xmat, (3, 3))
        ax = R @ [np.cos(self.turn), np.sin(self.turn), 0]
        return xpos + R @ [*self.centre, 0], float(np.arctan2(ax[1], ax[0]))

    def body_pose(self, pos, yaw: float) -> tuple[np.ndarray, float]:
        """Inverse of `pose` for an item lying flat: body position and yaw."""
        a = yaw - self.turn
        c, s = np.cos(a), np.sin(a)
        x, y = self.centre
        return np.asarray(pos) - [c * x - s * y, s * x + c * y, 0], a

    def add_to(self, spec: mujoco.MjSpec, name: str, pos, yaw: float) -> None:
        body = spec.worldbody.add_body(name=name, pos=pos, quat=[np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)])
        body.add_freejoint(name=f"{name}_free")
        for p in self.parts:
            body.add_geom(**{**dict(condim=6, friction=[self.friction, .002, .0002], solref=[.002, 1],
                                     priority=1), **p})


_ALONG_X = [0.7071068, 0, 0.7071068, 0]


def _butt(rng: np.random.Generator, kind: str) -> Litter:
    dia, length = rng.uniform(.0074, .0081), rng.uniform(.020, .035)
    wet = rng.random() < .25
    mass = rng.uniform(.00037, .00044) * (rng.uniform(1.5, 3.7) if wet else 1.0)
    mu = rng.uniform(.3, .5) if wet else rng.uniform(.45, .75)
    split = min(.021, length * .75)              # filter part, then the paper stub
    a, b = -length / 2, length / 2
    if kind == "butt_crushed":
        w, h = dia * 1.3, dia * .55
        parts = [dict(type=G.mjGEOM_BOX, size=[(x1 - x0) / 2, w / 2, h / 2], pos=[(x0 + x1) / 2, 0, 0],
                      mass=mass * (x1 - x0) / length, rgba=c)
                 for x0, x1, c in ((a, a + split, FILTER), (a + split, b, PAPER))]
        return Litter(kind, length, w, h, mass, mu, parts)
    if kind == "butt_bent":
        ang, half = rng.uniform(.35, .9), length / 2
        r = dia / 2
        end = [(half - r) * np.cos(ang), (half - r) * np.sin(ang), 0]
        parts = [dict(type=G.mjGEOM_CAPSULE, size=[r, 0, 0], fromto=[-half + r, 0, 0, 0, 0, 0],
                      mass=mass / 2, rgba=FILTER),
                 dict(type=G.mjGEOM_CAPSULE, size=[r, 0, 0], fromto=[0, 0, 0, *end], mass=mass / 2, rgba=PAPER)]
        a, b = np.array([-half + r, 0]), np.array(end[:2])
        along = (b - a) / np.linalg.norm(b - a)
        across = np.array([-along[1], along[0]])
        bow = -a @ across                     # distance from the chord to the bend
        centre = (a + b) / 2 + across * bow / 2
        return Litter(kind, float(np.linalg.norm(b - a) + dia), float(abs(bow) + dia), dia, mass, mu, parts,
                      tuple(centre), (turn := float(np.arctan2(along[1], along[0]))),
                      tuple((float((q - centre) @ along), float((q - centre) @ across), h - turn, dia)
                            for q, h in ((a / 2, 0.0), (b / 2, ang))))
    parts = [dict(type=G.mjGEOM_CYLINDER, size=[dia / 2, (x1 - x0) / 2, 0], pos=[(x0 + x1) / 2, 0, 0],
                  quat=_ALONG_X, mass=mass * (x1 - x0) / length, rgba=c)
             for x0, x1, c in ((a, a + split, FILTER), (a + split, b, PAPER))]
    return Litter("butt_round", length, dia, dia, mass, mu, parts)


def _box(kind, l, w, h, mass, mu, rgba):
    return Litter(kind, l, w, h, mass, mu, [dict(type=G.mjGEOM_BOX, size=[l / 2, w / 2, h / 2], mass=mass, rgba=rgba)])


def _cyl(kind, l, dia, mass, mu, rgba):
    return Litter(kind, l, dia, dia, mass, mu, [dict(type=G.mjGEOM_CYLINDER, size=[dia / 2, l / 2, 0],
                                                     quat=_ALONG_X, mass=mass, rgba=rgba)])


BUTTS = ("butt_round", "butt_crushed", "butt_bent")
MIXED = ("bottle_cap", "can", "bottle", "cup", "wrapper", "stick")
SMALL = (*BUTTS, "bottle_cap", "wrapper", "stick", "glass_shard")     # small enough for the tweezer


EXTRA = ("carton", "bag", "glass_shard")


def make(kind: str, rng: np.random.Generator) -> Litter:
    mu = rng.uniform(.3, .6)
    if kind in BUTTS:
        return _butt(rng, kind)
    if kind == "bottle_cap":
        return _box(kind, .029, .029, rng.uniform(.006, .014), .0025, mu, (.1, .3, .8, 1))
    if kind == "can":
        return _cyl(kind, .115, rng.uniform(.045, .066), .014, mu, (.8, .1, .1, 1))
    if kind == "bottle":
        return _cyl(kind, .20, .064, rng.uniform(.018, .06), mu, (.6, .8, .9, 1))
    if kind == "cup":
        return _cyl(kind, .09, rng.uniform(.05, .07), .010, mu, (.95, .95, .95, 1))
    if kind == "wrapper":                        # crumpled, treated as rigid
        return _box(kind, .05, .03, rng.uniform(.008, .025), .002, mu, (.9, .7, .1, 1))
    if kind == "stick":                          # ice-cream stick or straw
        return _box(kind, .11, .009, .003, .0015, mu, (.8, .65, .45, 1))
    if kind == "carton":                         # small drink carton, lying down
        return _box(kind, .105, .060, .040, .010, mu, (.95, .6, .2, 1))
    if kind == "bag":                            # crumpled, treated as rigid
        return _box(kind, .11, .075, rng.uniform(.025, .05), .005, mu, (.85, .85, .9, 1))
    if kind == "glass_shard":
        return _box(kind, rng.uniform(.02, .04), rng.uniform(.012, .025), .004, .005, mu, (.3, .6, .35, 1))
    raise ValueError(f"unknown litter kind {kind!r}")
