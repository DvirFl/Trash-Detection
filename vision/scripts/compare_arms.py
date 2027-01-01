"""Time to clear an area with two or four arms. Kinematic: no missed grasps, no arms waiting for each other on the ground.

The rover knows only what its mast camera has seen. Reach comes from the arm package's inverse kinematics.
"""
import argparse
import csv
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from itertools import product
from pathlib import Path

import numpy as np

from cameras import CELL, EXTENT, seen

from rover_vision.crew import Crew, Item, Motion, _sampled, best_stop
from rover_vision.garbage_map import to_base
from rover_vision.plan import FOOTPRINT, lanes

ARMS = os.environ.get("ROVER_ARMS_DIR", str(Path(__file__).resolve().parents[2] / "arms"))
T, G = "tweezer", "tines"                          # tines also take the flat items, as in garbage_sim
MIXES = {"butts": 0.0, "street": 0.21, "general": 0.5}        # share of items that need the tines
DRIFT, WRIST = 0.02, 0.06                          # position error per m driven since last seen; what the arm's camera can correct, m
STALE = 0.3                                        # value of an item not seen for so long that the arm may miss it
CHANGE = 14.0                                      # s per gripper change, measured in garbage_sim
NAMES = ("fl", "fr", "rl", "rr")
CREWS = {                                          # gripper per arm at the start, changes allowed
    "two TT": ("TT", True), "two TG": ("TG", True), "two TG fixed": ("TG", False),
    "four TTTT": ("TTTT", True), "four TTGG": ("TTGG", True), "four TTGG fixed": ("TTGG", False),
    "four GGTT fixed": ("GGTT", False), "four TGGT": ("TGGT", True),
}


def rover_arms(folder):
    sys.path.insert(0, str(folder))
    from rover_arms import design, grippers, ik
    return design, {k: grippers.MAKERS[k](k) for k in (T, G)}, ik


def make_reach(folder):
    """reach(arm, kind, xy): some tool angle works, with a 13 cm straight approach, clear of wheels, mast and the other side."""
    design, tools, ik = rover_arms(folder)

    def reach(arm, kind, p):
        a = design.BY_NAME[arm]
        x, y = p
        if y * a.side < -0.06 or (x < 0.41 and abs(y) < 0.37) or np.hypot(x - a.mount[0], y - a.mount[1]) > 0.72:
            return False
        yaw = np.arctan2(y - a.mount[1], x - a.mount[0])
        if a.side * yaw < -np.radians(35):
            return False
        for pitch in np.radians((90, 75, 60)):
            d = np.array([np.cos(yaw) * np.cos(pitch), np.sin(yaw) * np.cos(pitch), -np.sin(pitch)])
            try:
                for back in (0.0, 0.13):
                    ik.solve(a, np.array([x, y, -design.BASE_Z]) - d * back, pitch, 0.0, tools[kind])
                return True
            except ik.Unreachable:
                pass
        return False
    return reach


@lru_cache(maxsize=None)
def crew_of(grippers, changing, cycle, folder):
    """Front arms with a tweezer use the front tin, so only the other trips cross the rear arm's space."""
    arms = NAMES[:len(grippers)]
    kinds = dict(zip("TG", (T, G)))
    opts = [(a, k) for a in arms for k in (T, G)]
    return Crew({a: kinds[g] for a, g in zip(arms, grippers)}, dict.fromkeys(opts, cycle), _sampled(make_reach_once(folder)),
                dict.fromkeys(opts, CHANGE) if changing else {}, {(a, T): 0.0 for a in ("fl", "fr")}, drive_on=True)


make_reach_once = lru_cache(maxsize=None)(make_reach)


def litter(rng, length, width, density, tines, groups):
    n = max(1, rng.poisson(density * length * width))
    lo, hi = [0.1, 0.1], [length - 0.1, width - 0.1]
    xy = rng.uniform(lo, hi, (n, 2))
    if groups:
        c = rng.uniform(lo, hi, (groups, 2))
        xy = np.clip(rng.normal(c[rng.integers(groups, size=n)], 0.3), lo, hi)
    return [Item(str(i), *p, G if rng.random() < tines else T) for i, p in enumerate(xy)]


def clear(crew_name, mix, density, seed, width=4.0, length=6.0, groups=0, spacing=0.75, curbs=False, cycle=7.5,
          folder=ARMS, search="stop",
          sight=1.0, **plan):
    rng = np.random.default_rng([seed, int(density * 10), list(MIXES).index(mix), groups])
    left = {i.id: i for i in litter(rng, length, width, density, MIXES[mix], groups)}
    total, motion, known = len(left), Motion(), {}
    held, changing = CREWS[crew_name]
    busy = {}
    b, f, w = FOOTPRINT
    feet = np.array([(b, -w), (b, w), (f, -w), (f, w)])

    def allowed(p):
        """Wheels stay on the sidewalk. Its ends are open."""
        if not curbs:
            return np.ones(len(p), bool)
        y = p[:, 1:2] + np.sin(p[:, 2:]) * feet[:, 0] + np.cos(p[:, 2:]) * feet[:, 1]
        return ((y > 0) & (y < width)).all(1)

    view = seen(len(held), folder, sight)
    age, lost, old = {}, 0, []          # odometer reading when each item was last in view

    def look(p):
        for i in list(left.values()):
            a, b = np.floor((to_base(p, np.array([i.x, i.y])) + EXTENT) / CELL).astype(int)
            if 0 <= min(a, b) and max(a, b) < len(view[i.kind]) and view[i.kind][a, b]:
                known[i.id], age[i.id] = i, odo

    def move(q):
        nonlocal odo
        for k in np.linspace(0, 1, 2 + int(np.hypot(*(q[:2] - pose[:2])) / 0.2)):
            look(pose + k * (q - pose))
        odo += float(np.hypot(*(q[:2] - pose[:2])))
        look(q)
        return float(motion.time(pose, q[None])[0])
    pose, todo = np.array([-0.5, 0.4, 0.0]), list(lanes([(0, 0), (length, 0), (length, width), (0, width)], spacing))
    t = drive = odo = 0.0
    work, stops, changes = dict.fromkeys(NAMES[:len(held)], 0), 0, 0
    look(pose)
    if search == "map":                                # a drone has mapped everything beforehand
        known, age, todo = dict(left), dict.fromkeys(left, 0.0), []
    while left and t < 36000:
        crew = crew_of(held, changing, cycle, folder)
        items = [i._replace(value=1.0 if DRIFT * (odo - age[i.id]) < 0.8 * WRIST else STALE) for i in known.values() if i.id in left
                 and (not todo or np.hypot(i.x - pose[0], i.y - pose[1]) < 1.6)]
        stop = best_stop(pose, items, crew, motion, busy, allowed, **plan) if items and not (search == "scan" and todo) else None
        if stop is None:
            if not todo:
                break
            q = np.array([*todo[0], np.arctan2(*(todo[0] - pose[:2])[::-1])])
            todo.pop(0)
            dt = np.hypot(*(q[:2] - pose[:2])) / motion.speed + abs((q[2] - pose[2] + np.pi) % (2 * np.pi) - np.pi) / motion.spin
            move(q)
            busy = {a: max(0.0, b - dt) for a, b in busy.items()}
        else:
            q = np.array(stop.pose)
            dt = move(q) + motion.look
            t += stop.work
            stops += 1
            new = "".join("T" if stop.grippers[a] == T else "G" for a in crew.arms)
            changes += sum(x != y for x, y in zip(held, new))
            held, busy = new, stop.busy
            for a, ids in stop.jobs.items():
                work[a] += len(ids)
                for i in ids:
                    old.append(DRIFT * (odo - age[i]))
                    if old[-1] > WRIST:                # the arm's camera does not find it there: the trip was wasted
                        lost += 1
                        del known[i]
                    else:
                        del left[i]
        t, drive, pose = t + dt, drive + dt, q
    t += max(busy.values(), default=0.0)
    return dict(crew=crew_name, mix=mix, density=density, groups=groups, width=width, spacing=spacing, search=search, sight=sight, seed=seed,
                items=total, left=len(left), minutes=t / 60, moving=drive / t, metres=odo, live=float(np.mean(np.array(old) == 0)), lost=lost / total, stops=stops, changes=changes,
                **{f"busy_{a}": work.get(a, 0) * cycle / t for a in NAMES})


def _call(kw):
    return clear(**kw)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--crews", nargs="+", default=list(CREWS))
    p.add_argument("--mixes", nargs="+", default=["general", "butts"])
    p.add_argument("--densities", type=float, nargs="+", default=[1, 5, 15], help="items per m2")
    p.add_argument("--spacings", type=float, nargs="+", default=[1.2], help="m between search lanes")
    p.add_argument("--search", nargs="+", default=["scan"], choices=("stop", "scan", "map"),
                   help="stop: pick as soon as something is seen. scan: drive all lanes once first. map: a drone did that")
    p.add_argument("--sight", type=float, nargs="+", default=[1.0], help="scales the distance at which litter is found")
    p.add_argument("--lonely", type=float, nargs="+", default=[0.5])
    p.add_argument("--seeds", type=int, default=4)
    p.add_argument("--first-seed", type=int, default=0, help="tune on other layouts than the ones you report")
    p.add_argument("--width", type=float, default=4.0)
    p.add_argument("--length", type=float, default=6.0)
    p.add_argument("--groups", type=int, default=0)
    p.add_argument("--curbs", action="store_true", help="the rover may not leave the long sides")
    p.add_argument("--out", type=Path)
    a = p.parse_args()
    cases = list(product(a.mixes, a.densities, a.crews, a.spacings, a.lonely, a.search, a.sight))
    jobs = [dict(crew_name=c, mix=m, density=d, spacing=g * w, lonely=o, search=z, sight=w, seed=s,
                 width=a.width, length=a.length, groups=a.groups, curbs=a.curbs)
            for m, d, c, g, o, z, w in cases for s in range(a.first_seed, a.first_seed + a.seeds)]
    with ProcessPoolExecutor() as pool:
        rows = []
        for r in pool.map(_call, jobs):
            rows.append(r)
            print(f"{len(rows)}/{len(jobs)}", end="\r", file=sys.stderr, flush=True)
    if a.out:
        with a.out.open("w", newline="") as f:
            w = csv.DictWriter(f, rows[0])
            w.writeheader()
            w.writerows(rows)
    print(f"{'mix':8}{'per m2':>7} {'crew':11}{'sight':>5} {'search':6}{'items/min':>10}{'cleared':>8}{'moving':>7}"
          f"{'metres':>7}{'live':>6}{'lost':>6}{'changes':>8}  busy share of each arm")
    for i, (m, d, c, g, o, z, w) in enumerate(cases):
        x = rows[i * a.seeds:(i + 1) * a.seeds]
        total = {k: sum(r[k] for r in x) for k in ("items", "left", "minutes")}
        mean = {k: np.mean([r[k] for r in x]) for k in ("moving", "metres", "live", "lost", "changes", *(f"busy_{k}" for k in NAMES))}
        done = total["items"] - total["left"]
        print(f"{m:8}{d:7g} {c:11}{w:5g} {z:6}{done / total['minutes']:10.2f}{done / total['items']:8.0%}{mean['moving']:7.0%}"
              f"{mean['metres']:7.0f}{mean['live']:6.0%}{mean['lost']:6.1%}{mean['changes']:8.1f}  "
              + " ".join(f"{mean[f'busy_{k}']:4.0%}" for k in NAMES))


if __name__ == "__main__":
    main()
