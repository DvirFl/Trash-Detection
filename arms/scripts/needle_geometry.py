"""Where do the two needles end up in a butt? Geometry only: it says nothing about real piercing or holding.

A try counts when the foot fits in the crack, both needles sit at least 3 mm inside the filter,
and no tip comes within 0.5 mm of the ground.
"""
import sys
from math import cos, radians, sin
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rover_arms.grippers import FOOT, NEEDLE_ANGLE, NEEDLE_DEPTH  # noqa: E402

MIN_IN, TIP_CLEAR = 0.003, 0.0005


def trial(rng, kind: str, crack: float, sd_xy: float, sd_yaw: float) -> str:
    dia, length = rng.uniform(.0074, .0081), rng.uniform(.020, .035)        # as in garbage_sim
    filt = min(.021, length * .75) if kind != "bent" else length / 2
    h, half_w = (dia * .55, dia * .65) if kind == "crushed" else (dia, dia / 2)
    bend = rng.uniform(.35, .9) / 2 if kind == "bent" else 0.0              # filter half against the crack
    slack = max(crack / 2 - half_w, 0) if crack else 0
    off = rng.uniform(-slack, slack)                                       # butt across the crack
    ex, ey, turn = rng.normal(0, sd_xy), rng.normal(0, sd_xy), rng.normal(0, sd_yaw)
    if crack:                                                              # the foot stays parallel to the crack
        half_foot = (FOOT[1] * cos(turn) + FOOT[2] * abs(sin(turn))) / 2
        room = crack / 2 - half_foot
        aim = float(np.clip(off, -max(room - .0005, 0), max(room - .0005, 0)))
        if abs(aim + ey) > room:
            return "foot hits edge"
        ey = aim + ey - off
    depth = min(NEEDLE_DEPTH, h - .001)
    half = turn - bend                                                     # needle plane against the filter axis
    near = max(abs(ey) - FOOT[1] / 2, 0)
    if near >= half_w:
        return "missed"
    top = h if kind == "crushed" else dia / 2 + np.sqrt((dia / 2)**2 - near**2)
    s = np.linspace(0, 1, 60)
    for k in (1, -1):
        u = k * (NEEDLE_DEPTH - depth * s) * np.tan(NEEDLE_ANGLE)          # along the needle plane
        z = top - depth * s
        x, y = ex + u * cos(half), ey + u * sin(half)
        inside = (abs(x) < filt / 2) & (z > 0) & (z < h)
        inside &= (abs(y) < half_w) if kind == "crushed" else (y**2 + (z - dia / 2)**2 < (dia / 2)**2)
        if inside.mean() * depth / cos(NEEDLE_ANGLE) < MIN_IN:
            return "too shallow"
        if z[-1] < TIP_CLEAR:
            return "tip near ground"
    return "ok"


if __name__ == "__main__":
    rng = np.random.default_rng(0)
    n = 4000
    for look, xy, yaw in (("wrist look, 1 mm, 3 deg", .001, 3), ("mast look, 2.5 mm, 7.5 deg", .0025, 7.5)):
        print(look)
        for kind in ("round", "bent", "crushed"):
            row = []
            for w in (0, .008, .010, .012, .015, .020):
                r = [trial(rng, kind, w, xy, radians(yaw)) for _ in range(n)]
                row.append(f"{'flat' if not w else f'{w * 1000:.0f} mm'} {r.count('ok') / n:.0%}")
            print(f"  {kind:8s}", "  ".join(row))
