"""Interchangeable grippers. Each is built in its coupling frame: +x points out of the arm.

Joint names carry the gripper's own name, so a gripper keeps its joints on any arm.
"""
from dataclasses import dataclass
from math import atan2, cos, hypot, radians as rad, sin
from typing import Callable

from .parts import Geom, Link
from .servos import STS3215

BLADE_W, BLADE_T, BLADE_L = 0.004, 0.0009, 0.050
LIP = 0.0008                 # inward lip at the blade tip, which hooks under a butt
BLADE_K = 3 * 200e9 * BLADE_W * BLADE_T**3 / 12 / BLADE_L**3   # N/m at each tweezer tip
PLATE = (0.010, 0.034, 0.018)   # gripper half of the coupling: thickness, width, height


@dataclass(frozen=True)
class Gripper:
    name: str                # unique, e.g. "tweezer_fl"
    kind: str                # tweezer | needle | tines | flat
    links: tuple
    reach: float             # coupling face to grasp point
    tip: float               # coupling face to the furthest tip, jaws closed
    jaw: str                 # driven joint, which is also the actuator name
    open_cmd: float
    close_cmd: float
    opening: Callable[[float], float]     # jaw command -> clear span, m
    payload: float
    pitch: float = rad(90)   # usual approach, below horizontal
    datum: str = "base"      # grasp point sits at the item's base or on its top

    @property
    def mass(self) -> float:
        return sum(l.mass for l in self.links)


def _plate() -> Geom:
    return Geom("box", PLATE, (0.005, 0, 0), color="steel")


def tweezer(n: str) -> Gripper:
    links = [
        Link(f"{n}_base", "", (0, 0, 0), 0.020, (_plate(),), joint="fixed"),
        # Sprung float: the tips can land on a surface whose height is 15 mm uncertain.
        Link(f"{n}_float", f"{n}_base", (0.010, 0, 0), 0.085, (
            Geom("box", (0.036, 0.046, 0.026), (0.018, 0, 0), color="servo"),),
            joint="slide", axis=(-1, 0, 0), range=(0.0, 0.015), spring=(150.0, 3.0, 1.2)),
    ]
    for s, side in ((1, "a"), (-1, "b")):
        links.append(Link(
            f"{n}_jaw_{side}", f"{n}_float", (0.036, 0, 0), 0.010, (
                Geom("box", (0.010, 0.008, 0.014), (0.005, s * 0.005, 0)),
                # Spring-steel blade, 50 mm free length. Its bend, about 1.2 N/mm, sets the grip force.
                Geom("box", (0.050, BLADE_T, BLADE_W), (0.033, s * (0.0005 + BLADE_T / 2), 0), color="steel"),
                Geom("box", (0.014, 0.0005, BLADE_W), (0.051, s * 0.00025, 0), color="rubber", pad=True),
                Geom("box", (0.0008, LIP + 0.0005, BLADE_W), (0.0576, s * (0.0005 - LIP) / 2, 0),
                     color="rubber", pad=True)),
            joint="slide", axis=(0, s, 0), range=(LIP, 0.020),
            servo=STS3215 if s > 0 else None, ratio=100.0, gains=(2 * BLADE_K, 30, 10.0),
            mimic=() if s > 0 else (f"{n}_jaw_a", 1.0)))
    return Gripper(n, "tweezer", tuple(links), 0.098, 0.104, f"{n}_jaw_a", 0.020, LIP,
                   lambda q: 2 * (q - LIP), 0.05)


def _tine(y, s):
    """Curved tine in the x-z plane. s = +1 upper jaw, -1 lower jaw."""
    pts = [(0.0, 0.010), (0.045, 0.030), (0.090, 0.026), (0.125, 0.004)]
    return tuple(Geom("capsule", (0.003,), ends=(x0, y, s * z0, x1, y, s * z1),
                      color="rubber" if i == 2 else "steel", pad=i > 0)
                 for i, ((x0, z0), (x1, z1)) in enumerate(zip(pts, pts[1:])))


def tines(n: str) -> Gripper:
    links = [Link(f"{n}_base", "", (0, 0, 0), 0.110, (
        _plate(), Geom("box", (0.048, 0.046, 0.026), (0.034, 0, 0), color="servo")), joint="fixed")]
    # Interleaved tines: 3 above, 2 below. Grass and twigs pass between them.
    for s, side, ys in ((1, "a", (-0.03, 0.0, 0.03)), (-1, "b", (-0.015, 0.015))):
        geoms = (Geom("box", (0.010, 0.070, 0.008), (0, 0, s * 0.008)),) + sum((_tine(y, s) for y in ys), ())
        links.append(Link(
            f"{n}_jaw_{side}", f"{n}_base", (0.063, 0, s * 0.006), 0.045, geoms, axis=(0, -s, 0),
            range=(rad(-4), rad(55)), servo=STS3215 if s > 0 else None, gains=(20, 0.5, 1.5),
            mimic=() if s > 0 else (f"{n}_jaw_a", 1.0)))
    return Gripper(n, "tines", tuple(links), 0.168, 0.191, f"{n}_jaw_a", rad(55), rad(-4),
                   lambda q: 2 * (.006 + .125 * sin(q) + .004 * cos(q) - .003), 0.50)


def flat(n: str) -> Gripper:
    """Two wide jaws with lipped rubber edges, for paper, film and trays: they close from both sides of the item."""
    links = [
        Link(f"{n}_base", "", (0, 0, 0), 0.020, (_plate(),), joint="fixed"),
        Link(f"{n}_float", f"{n}_base", (0.010, 0, 0), 0.090, (
            Geom("box", (0.048, 0.046, 0.026), (0.024, 0, 0), color="servo"),),
            joint="slide", axis=(-1, 0, 0), range=(0.0, 0.015), spring=(150.0, 3.0, 1.2)),
    ]
    pts = [(0.0, 0.010), (0.045, 0.030), (0.108, 0.002)]
    for s, side in ((1, "a"), (-1, "b")):
        geoms = [Geom("box", (0.010, 0.060, 0.008), (0, 0, s * 0.008))]
        for (x0, z0), (x1, z1) in zip(pts, pts[1:]):
            geoms.append(Geom("box", (hypot(x1 - x0, z1 - z0), 0.060, 0.0015), ((x0 + x1) / 2, 0, s * (z0 + z1) / 2),
                              pitch=-s * atan2(z1 - z0, x1 - x0)))
        geoms += [Geom("box", (0.008, 0.060, 0.0020), (0.109, 0, s * 0.0015), color="rubber", pad=True),
                  Geom("box", (0.0025, 0.060, 0.0040), (0.1135, 0, 0), color="rubber", pad=True)]
        links.append(Link(
            f"{n}_jaw_{side}", f"{n}_float", (0.053, 0, s * 0.006), 0.045, tuple(geoms), axis=(0, -s, 0),
            range=(rad(-2), rad(40)), servo=STS3215 if s > 0 else None, gains=(20, 0.5, 1.5),
            mimic=() if s > 0 else (f"{n}_jaw_a", 1.0)))
    return Gripper(n, "flat", tuple(links), 0.063 + 0.108, 0.063 + 0.115, f"{n}_jaw_a", rad(40), rad(-2),
                   lambda q: 2 * (.006 + .109 * sin(q) - .002 * cos(q)), 0.15)


NEEDLE_ANGLE, NEEDLE_D = rad(35), 0.0008     # from the tool axis; diameter
NEEDLE_DEPTH = 0.0055                        # below the foot, measured along the tool axis
FOOT = (0.045, 0.004, 0.012)                 # neck length, thickness across a crack, width along it


def needle(n: str) -> Gripper:
    """Two needles that cross inside a dry butt, like an X, in the plane of the crack.

    The foot rests on top of the butt and sets the depth. Retracting pulls the needles back
    through the foot, which pushes the butt off. A return spring keeps them retracted unpowered.
    """
    c, s = cos(NEEDLE_ANGLE), sin(NEEDLE_ANGLE)
    foot = 0.036 + FOOT[0]                   # foot face, in the float frame
    stroke, park = NEEDLE_DEPTH / c, 0.002 / c
    links = [
        Link(f"{n}_base", "", (0, 0, 0), 0.020, (_plate(),), joint="fixed"),
        Link(f"{n}_float", f"{n}_base", (0.010, 0, 0), 0.095, (
            Geom("box", (0.036, 0.046, 0.026), (0.018, 0, 0), color="servo"),
            Geom("box", FOOT, (0.036 + FOOT[0] / 2, 0, 0))),
            joint="slide", axis=(-1, 0, 0), range=(0.0, 0.015), spring=(150.0, 3.0, 1.2)),
    ]
    for k, side in ((1, "a"), (-1, "b")):
        # Tips meet the centre line at full depth; 0.5 mm apart sideways so that they can cross.
        y, z0 = k * 0.0005 + 0.0, k * NEEDLE_DEPTH * s / c
        d = (c, 0, -k * s)                   # needle direction
        tip = (-park * c, y, k * park * s)   # tip at q = 0, from where the needle leaves the foot
        links.append(Link(
            f"{n}_jaw_{side}", f"{n}_float", (foot, 0, z0), 0.003, (
                Geom("capsule", (NEEDLE_D / 2,), ends=(*(t - 0.020 * e for t, e in zip(tip, d)), *tip),
                     color="steel"),),
            joint="slide", axis=d, range=(0.0, stroke + park), servo=STS3215 if k > 0 else None, ratio=100.0,
            gains=(4000, 20, 12.0), mimic=() if k > 0 else (f"{n}_jaw_a", 1.0)))
    return Gripper(n, "needle", tuple(links), 0.010 + foot, 0.010 + foot, f"{n}_jaw_a", 0.0, stroke + park,
                   lambda q: 0.0, 0.01, datum="top")


MAKERS = {"needle": needle, "tweezer": tweezer, "tines": tines, "flat": flat}


NARROW, FLAT = 0.034, 0.012      # m: widest item for the tweezer (it opens 38 mm), tallest for the flat gripper
SMALL = ("cigarette_butt", "bottle_cap", "stick")


def choose(label: str, width: float, height: float) -> str:
    """Gripper kind from size (m); width is the shorter side seen from above. The label only settles near ties."""
    limit = NARROW + (0.002 if label in SMALL else 0.0)
    if width <= limit:
        return "tweezer"
    return "flat" if height <= FLAT else "tines"
