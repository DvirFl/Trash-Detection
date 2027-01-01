"""Check reach areas, loads, tool changes and tipping. Prints only what fails, and the worst loads."""
import sys
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from math import radians
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rover_arms import ik  # noqa: E402
from rover_arms.analysis import Statics, check_collect, interp, swap_path  # noqa: E402
from rover_arms.design import AREAS, FAR, BASE_Z, BY_NAME, SLOTS, START  # noqa: E402


def area(job):
    name, arm, gripper, loadout, z, pitch, kg, (xs, ys) = job
    s, a = Statics(loadout), BY_NAME[arm]
    bad, unreachable, top = Counter(), 0, (0, "")
    n = 0
    for x in np.linspace(*xs, 5):
        for y in np.linspace(*ys, 6):
            n += 1
            try:
                hit = check_collect(s, a, (x, y, z - BASE_Z), pitch)
            except ik.Unreachable:
                unreachable += 1
                continue
            bad.update(hit)
            s.carry_all()
            s.set(ik.solve(a, (x, y, z - BASE_Z), pitch, 0.0, s.tool[arm]))
            t = s.torques(a, kg)
            top = max(top, max((v, k) for k, v in t.items()))
    return (f"{name:34s} {n} points, {unreachable} unreachable, worst load {top[0]:.0%} {top[1]}, "
            f"hits: {dict(bad.most_common(3)) or 'none'}")


def swaps() -> list[str]:
    out = []
    for a in ("fl", "fr"):
        for slot in SLOTS:
            for holding in (False, True):
                s = Statics({g: w for g, w in START.items() if w not in (a, slot)})
                try:
                    hit = set().union(*(s.set(q) or s.hits(a) for q in interp(swap_path(BY_NAME[a], slot, holding))))
                    out.append(f"{a} {slot} {'return' if holding else 'fetch':6s} {sorted(hit) or 'clear'}")
                except ik.Unreachable as e:
                    out.append(f"{a} {slot} {e}")
    return list(dict.fromkeys(out))


def jobs():
    fit = lambda g: {g: "fl", "tweezer_fl": "slot_1", "tweezer_fr": "fr", "tweezer_rl": "rl", "tweezer_rr": "rr"}  # noqa: E731
    down, A = np.pi / 2, AREAS
    return [
        ("front, tweezer", "fl", "tweezer", None, .004, down, .05, A["fl", "tweezer"]),
        ("front, tweezer, far", "fl", "tweezer", None, .004, down, .05, FAR["fl", "tweezer"]),
        ("rear, tweezer", "rl", "tweezer", None, .004, down, .05, A["rl", "tweezer"]),
        ("front, needle", "fl", "needle", fit("needle_1"), .008, down, .01, A["fl", "needle"]),
        ("front, tines, can", "fl", "tines", fit("tines_1"), .033, down, .05, A["fl", "tines"]),
        ("front, tines, 0.5 kg, near half", "fl", "tines", fit("tines_1"), .033, down, .5, ((.40, .50), (.06, .25))),
        ("front, tines held low", "fl", "tines", fit("tines_1"), .08, radians(12), .05, ((.60, .80), (.06, .30))),
        ("front, flat", "fl", "flat", fit("flat_1"), .004, down, .15, A["fl", "flat"]),
    ]


if __name__ == "__main__":
    with ProcessPoolExecutor() as ex:
        print(*ex.map(area, jobs()), sep="\n")
    print(*swaps(), sep="\n")
    s = Statics()
    for x in (.4, .6):
        for n, y in (("fl", .3), ("fr", -.3)):
            s.set(ik.solve(BY_NAME[n], (x, y, .004 - BASE_Z), tool=s.tool[n]))
    mujoco.mj_forward(s.m, s.d)
    print(f"both front arms out: tips at {s.tip_margin({'fl': .05, 'fr': .05}):.0f} deg, mass {s.m.body_mass.sum():.1f} kg")
