"""Weights and holding torques of the arm as drawn, along real pick-and-drop paths."""
from functools import lru_cache

import numpy as np

from . import joints as J, turret as T
from .assembly import ELBOW_SERVOS, FORE, UPPER, links, poses

ASA, FILL = 1.07e-6, 0.70                # kg/mm3; share of a part's volume that is plastic (4 walls, 30 % infill)
ALU, STEEL = 2.70e-6, 7.9e-6
SERVO_KG = {"turret": 0.055, "shoulder": 0.055, "elbow": 0.055, "wrist": 0.055, "roll": 0.055, "tweezer": 0.055, "needle": 0.055, "rake": 0.055}
HARDWARE = {"upper": 0.060, "fore": 0.040, "wrist": 0.015, "roll": 0.010, "turret": 0.060}      # screws, inserts, cable (estimate)
RATED = {"turret": 0.98, "upper": 1.96, "fore": 0.98 * ELBOW_SERVOS, "wrist": 0.98, "roll": 0.98}          # N*m: ST3215, two at the shoulder
RATED_STRONG = RATED | {"upper": 3.14, "fore": 1.57 * ELBOW_SERVOS}                                           # STS3250 at shoulder and elbow


def mass(name: str, part) -> float:
    if name == "camera":
        return 0.020                                     # with its cable: a guess
    if name.startswith("servo_") and "plate" not in name:
        return SERVO_KG[name.split("_")[1]]
    rho = ALU if "tube" in name else STEEL if name.startswith(("blade_l", "blade_r", "guide", "slide_s", "wires", "rake_pivots", "needle_l", "needle_r", "needle_pin")) else ASA * FILL
    return part.volume * rho


@lru_cache
def link_masses(hand="needle") -> dict:
    """{link: (kg, centre of mass in the link frame)}"""
    out = {}
    for link, parts in links("cart", hand).items():
        if link == "deck":
            continue
        m = {n: mass(n, p) for n, p in parts.items()}
        c = {n: np.array(tuple(p.center())) for n, p in parts.items()}
        kg = sum(m.values())
        out[link] = (kg + HARDWARE.get(link, 0), sum(m[n] * c[n] for n in m) / kg)
    return out


SPRING_TOP = 50.0                        # mast hole used, mm above the shoulder axis
# Each side of the arm, N/m, m (hook to hook), N. Wire x outside diameter x body length, mm: 1.0 x 9 x 40 and 1.0 x 8 x 40.
SPRING = {"k": 386.0, "free": 0.053, "preload": 5.0, "count": 2}
STRONG_SPRING = {"k": 575.0, "free": 0.050, "preload": 6.0, "count": 2}      # with STS3250 servos, for a full 0.5 L bottle


def spring_torque(upper: float, s=SPRING, top=SPRING_TOP) -> float:
    """Lift of the two shoulder springs about the shoulder, N*m, positive up."""
    a = np.array([np.cos(upper), -np.sin(upper)]) * J.SPRING_PIN / 1000
    d = np.array([0, top / 1000]) - a
    length = np.hypot(*d)
    f = s["preload"] + s["k"] * max(0, length - s["free"]) if length > s["free"] else 0.0
    return s["count"] * f * (a[0] * d[1] - a[1] * d[0]) / length


def torques(q: dict, item=0.001, spring=SPRING, hand="needle") -> dict:
    """Holding torque per joint, N*m."""
    tf = poses(q, hand=hand)
    chain = ["upper", "fore", "wrist", "roll", "slide", "jaw_a", "jaw_b", "pinion"]
    pts = [(link, m, (tf[link] @ [*c, 1])[:3]) for link, (m, c) in link_masses(hand).items() if link in chain]
    pts.append(("jaw_a", item, (tf["roll"] @ [{"needle": 100, "tweezer": 98, "rake": 110}[hand], 0, 0, 1])[:3]))
    out = {}
    for j in ("upper", "fore", "wrist"):
        o, ax = tf[j][:3, 3], tf[j][:3, 1]
        out[j] = sum(np.cross((p - o) / 1000, [0, 0, -9.81 * m]) @ ax for link, m, p in pts if chain.index(link) >= chain.index(j))
    if spring:
        out["upper"] -= spring_torque(q["upper"], spring)
    return out
