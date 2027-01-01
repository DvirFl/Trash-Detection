"""Weights and holding torques of the arm as drawn, along real pick-and-drop paths."""
from functools import lru_cache

import numpy as np

from rover_arms import ik
from rover_arms.analysis import collect_path, interp
from rover_arms.design import BASE_Z, BY_NAME, GRIPPERS

from . import joints as J, turret as T
from .assembly import FORE, UPPER, links, poses

ASA, FILL = 1.07e-6, 0.70                # kg/mm3; share of a part's volume that is plastic (4 walls, 30 % infill)
ALU, STEEL, PLY = 2.70e-6, 7.9e-6, 0.65e-6
SERVO_KG = {"turret": 0.075, "shoulder": 0.075, "elbow": 0.075, "wrist": 0.055, "roll": 0.055, "tweezer": 0.055}
HARDWARE = {"upper": 0.060, "fore": 0.040, "wrist": 0.015, "slide": 0.010, "turret": 0.060}      # screws, inserts, cable (estimate)
RATED = {"turret": 1.57, "upper": 2 * 1.57, "fore": 2 * 1.57, "wrist": 0.98, "roll": 0.98}         # N*m, servo data sheets
MOUNT = np.array(BY_NAME["fl"].mount) * 1000


def mass(name: str, part) -> float:
    if name.startswith("servo_") and "plate" not in name:
        return SERVO_KG[name.split("_")[1]]
    rho = ALU if "tube" in name else STEEL if name.startswith(("blade_l", "blade_r", "guide", "slide_s")) else PLY if name in ("stand", "board") else ASA * FILL
    return part.volume * rho


@lru_cache
def link_masses() -> dict:
    """{link: (kg, centre of mass in the link frame)}"""
    out = {}
    for link, parts in links().items():
        if link == "deck":
            continue
        m = {n: mass(n, p) for n, p in parts.items()}
        c = {n: np.array(tuple(p.center())) for n, p in parts.items()}
        kg = sum(m.values())
        out[link] = (kg + HARDWARE.get(link, 0), sum(m[n] * c[n] for n in m) / kg)
    return out


SPRING = {"k": 217.0, "free": 0.050, "preload": 3.0, "count": 2}      # N/m, hook to hook m, N. Wire 0.8, outside 8, body 40 mm
SMALL = {"turret": 0.98, "upper": 2 * 1.57, "fore": 2 * 0.98, "wrist": 0.98, "roll": 0.98}   # STS3250 only at the shoulder


def spring_torque(upper: float, top: float, s=SPRING) -> float:
    """Lift of the two shoulder springs about the shoulder, N*m, positive up."""
    a = np.array([np.cos(upper), -np.sin(upper)]) * J.SPRING_PIN / 1000
    d = np.array([0, top / 1000]) - a
    length = np.hypot(*d)
    f = s["preload"] + s["k"] * max(0, length - s["free"]) if length > s["free"] else 0.0
    return s["count"] * f * (a[0] * d[1] - a[1] * d[0]) / length


def torques(q: dict, item=0.001, spring=SPRING, top=70.0) -> dict:
    """Holding torque per joint, N*m."""
    tf = poses(q)
    chain = ["upper", "fore", "wrist", "roll", "slide", "jaw_a", "jaw_b", "pinion"]
    pts = [(link, m, (tf[link] @ [*c, 1])[:3]) for link, (m, c) in link_masses().items() if link in chain]
    pts.append(("jaw_a", item, (tf["slide"] @ [98, 0, 0, 1])[:3]))
    out = {}
    for j in ("upper", "fore", "wrist"):
        o, ax = tf[j][:3, 3], tf[j][:3, 1]
        out[j] = sum(np.cross((p - o) / 1000, [0, 0, -9.81 * m]) @ ax for link, m, p in pts if chain.index(link) >= chain.index(j))
    if spring:
        out["upper"] -= spring_torque(q["upper"], top, spring)
    return out


# Waiting pose for this arm. The simulated carry pose (-80, 155, 30) would push the real, larger tweezer into the deck.
REST = {"upper": np.radians(-80), "fore": np.radians(150), "wrist": 0.0}


def field_paths(xs=(0.40, 0.50, 0.60), ys=(0.06, 0.20, 0.40), step=0.06):
    """Poses of carry, pick, drop in the front tin and return, in the field test area."""
    a, tool = BY_NAME["fl"], GRIPPERS["tweezer_fl"]
    for x in xs:
        for y in ys:
            try:
                path = collect_path(a, tool, (x, y, 0.004 - BASE_Z))
            except ik.Unreachable as e:
                print("unreachable", x, y, e)
                continue
            path[0] = path[0] | {f"{a.name}_{k}": v for k, v in REST.items()}
            for q in interp(path, step):
                yield (x, y), {k.split("_")[1]: v for k, v in q.items()}
