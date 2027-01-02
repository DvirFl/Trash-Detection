"""Check reach areas, loads, tool changes and tipping. Prints only what fails, and the worst loads."""
import sys
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from itertools import product
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rover_arms import ik  # noqa: E402
from rover_arms.analysis import Statics, check_collect, check_loads, interp, named, swap_path  # noqa: E402
from rover_arms.design import AREAS, ARMS, ASIDE, BASE_Z, BY_NAME, FAR, SLOTS, START  # noqa: E402


OTHER = {"fl": "rl", "rl": "fl", "fr": "rr", "rr": "fr"}


def loadout(arm: str, kind: str) -> dict:
    """Give `arm` a gripper of this kind; the other arms and the rack keep theirs."""
    g = "flat_1" if kind == "flat" else "needle_1" if kind == "needle" else f"{kind}_{arm}"
    return {k: w for k, w in START.items() if w != arm and k != g} | {g: arm}


def area(job) -> str:
    """Hits along the whole pickup, and the worst load from pick to release, over an area."""
    arm, kind, z, kg, (xs, ys) = job
    s, a = Statics(loadout(arm, kind)), BY_NAME[arm]
    bad, unreachable, top, n = Counter(), 0, (0, ""), 0
    for x in np.linspace(*xs, 5):
        for y in np.linspace(*ys, 6):
            n += 1
            try:
                bad.update(check_collect(s, a, (x, y, z - BASE_Z)))
                top = max(top, check_loads(s, a, (x, y, z - BASE_Z), kg))
            except ik.Unreachable:
                unreachable += 1
    return (f"{arm} {kind:8s} {kg:4.2f} kg  {n} points, {unreachable} unreachable, worst load {top[0]:4.0%} {top[1]}, "
            f"hits: {dict(bad.most_common(3)) or 'none'}")


def swap_check(job) -> str:
    """One arm at one slot, both ways, while the other arm on that side waits at ASIDE."""
    arm, slot, kind = job
    a, g, out = BY_NAME[arm], f"{kind}_{arm}", set()
    try:
        for holding in (False, True):
            keep = {k: w for k, w in START.items() if w not in (arm, slot) and k != g} | ({g: arm} if holding else {})
            s = Statics(keep)
            s.carry_all()
            s.set(named(BY_NAME[OTHER[arm]], ASIDE[OTHER[arm]]))
            for q in interp(swap_path(a, slot, holding)):
                s.set(q)
                out |= s.hits(arm)
    except ik.Unreachable as e:
        return f"{arm} {slot} {kind:8s} {str(e)[4:]}"
    return f"{arm} {slot} {kind:8s} {sorted(out) or 'clear'}"


def tipping(kg: float) -> float:
    """Smallest slope that tips the rover, over the worst far poses of one to four arms with tines."""
    s, worst = Statics({f"tines_{a.name}": a.name for a in ARMS}), 90.0
    spots = {"f": ((.6, .1), (.55, .4), (.3, .6), (.13, .68)), "r": ((0, .6), (-.135, .66), (-.3, .6), (-.6, .4))}
    for names in (("fl",), ("rl",), ("fl", "fr"), ("rl", "rr"), ("fl", "rl"), ("fl", "fr", "rl", "rr")):
        for pts in product(*(spots[n[0]] for n in names)):
            s.carry_all()
            for n, (x, y) in zip(names, pts):
                s.set(ik.solve(BY_NAME[n], (x, BY_NAME[n].side * y, .15 - BASE_Z), tool=s.tool[n]))
            mujoco.mj_forward(s.m, s.d)
            worst = min(worst, s.tip_margin({n: kg for n in names}))
    return worst


if __name__ == "__main__":
    jobs = [("fl", "tweezer", .004, .05, FAR["fl", "tweezer"]), ("fl", "needle", .008, .01, AREAS["fl", "needle"])]
    for arm in ("fl", "rl"):
        jobs += [(arm, "tweezer", .004, .05, AREAS[arm, "tweezer"]), (arm, "flat", .004, .15, AREAS[arm, "flat"])]
        jobs += [(arm, "tines", .033, kg, AREAS[arm, "tines"]) for kg in (.05, .25, .5)]
    with ProcessPoolExecutor() as ex:
        areas = ex.map(area, jobs)
        swaps = ex.map(swap_check, [(a, s, k) for a in OTHER for s in SLOTS for k in ("tweezer", "tines")])
        tips = ex.map(tipping, (.1, .5))
        print(*areas, sep="\n")
        print(*(s for s in swaps if "limits" not in s), sep="\n")
        print("worst far poses tip at {:.0f} deg with 0.1 kg, {:.0f} deg with 0.5 kg in each hand".format(*tips))
    print(f"modelled mass {Statics().m.body_mass.sum():.1f} kg")
