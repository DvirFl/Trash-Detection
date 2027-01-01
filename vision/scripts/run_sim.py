"""Closed-loop sidewalk run: search, approach, aim, grasp. Reports coverage and aiming error."""
import argparse
import json
import time
from pathlib import Path

import cv2
import numpy as np

from rover_vision.detect import OnnxObbDetector
from rover_vision.mission import Mission, Mode
from rover_vision.plan import REACH, REACH_FOUR_ARMS, REACH_NO_FAR
from rover_vision.sim import Sidewalk, SimRover, TruthDetector
from rover_vision.types import BUTT, GraspResult, Outcome


def busiest(targets, arms) -> int:
    """Items handled by the busiest arm. The left and right front arms share the strip in the middle."""
    if arms == 1:
        return len(targets)
    load = {"fl": 0, "fr": 0, "rl": 0, "rr": 0}
    for g in sorted(targets, key=lambda g: -abs(g.position[1])):
        y = g.position[1]
        if g.from_memory:
            load["rl" if y > 0 else "rr"] += 1
        elif abs(y) < 0.06:
            load[min(("fl", "fr"), key=load.get)] += 1
        else:
            load["fl" if y > 0 else "fr"] += 1
    return max(load.values())


def box_reach(arm, kind, p):
    """Plain areas in place of the arm package's reach, so that this runs on its own."""
    x, y = p[0], p[1] * (1 if arm[1] == "l" else -1)
    return 0.42 <= x <= 0.58 and -0.04 <= y <= 0.38 if arm[0] == "f" else -0.28 <= x <= 0.0 and 0.42 <= y <= 0.60


def shared_stops(arms):
    """Arguments that make Mission plan stops for all arms: small items for the tweezer, the rest for the tines."""
    fitted = dict(list({"fl": "tweezer", "fr": "tweezer", "rl": "tines", "rr": "tines"}.items())[:arms])
    cycle = {(a, k): 7.5 for a in fitted for k in ("tweezer", "tines")}
    return {"crew": dict(reach=box_reach, cycle=cycle, fitted=fitted, change=dict.fromkeys(cycle, 14.0)),
            "kind_of": lambda label, width, height: "tweezer" if width <= 0.034 else "tines"}


def run(seed=0, model=None, conf=0.25, length=5.0, width=2.0, n=10, posts=(), dt=0.5, max_time=1200,
        half_opening=0.0095, shot=None, mount_deg=0.15, n_other=0, arms=1, groups=0, far=True,
        cycle=15.0, share=False, scan_first=False, trust=None):
    world = Sidewalk(length, width, n, posts=posts, seed=seed, n_other=n_other, groups=groups)
    rover = SimRover(world, (0.0, 0.35, 0.0), seed, mount_deg=mount_deg)
    det = OnnxObbDetector(model, conf) if model else TruthDetector(rover, seed=seed)
    area = [(0, 0), (length, 0), (length, width), (0, width)]
    m = Mission(rover.nominal, det, area, reach=REACH_FOUR_ARMS if arms == 4 else REACH if far else REACH_NO_FAR,
                scan_first=scan_first, trust=trust, **(shared_stops(arms) if share else {}))
    t, errors, false_grasps, wrong_type, memory, batches, trail = 0.0, [], 0, 0, 0, [], []
    while m.mode != Mode.DONE and t < max_time:
        img, z = rover.frame(image=model is not None)
        step = m.step(img, z, rover.odom.copy(), t)
        if shot and m.mode == Mode.LOOK:
            view = img.copy()
            for d in m.last[1]:
                cv2.polylines(view, [d.corners.astype(int)], True, (0, 0, 255), 2)
            cv2.imwrite(str(shot), view); shot = None
        rover.drive(step.command, dt)
        trail.append(rover.true.copy())
        t += dt
        if step.batch:
            batches.append(len(step.batch.targets))
            results = []
            for g in step.batch.targets:
                left = [b for b in world.items if not b.taken]
                truth = [(np.array(g.position) - rover.truth(b)[0], g.yaw - rover.truth(b)[1], b) for b in left]
                e, dyaw, b = min(truth, key=lambda q: np.linalg.norm(q[0]), default=(np.full(3, 9.0), 0, None))
                dyaw = (dyaw + np.pi / 2) % np.pi - np.pi / 2
                out = Outcome.MISSED
                if np.linalg.norm(e[:2]) > (0.04 if g.from_memory else 0.03):
                    false_grasps += 1
                else:
                    small = b.label == BUTT
                    xy, dz, da = np.linalg.norm(e[:2]), abs(e[2]), abs(np.degrees(dyaw))
                    memory += g.from_memory
                    if g.from_memory:                     # the arm's own camera corrects the aim
                        xy = da = 0.0
                    elif small:
                        errors.append([xy, dz, da])
                    wrong_type += g.label != b.label
                    if xy < (half_opening if small else 0.02) and dz < 0.012 and (da < 25 or b.length < 1.4 * b.width):
                        world.take(b)
                        out = Outcome.SUCCESS
                results.append((g.id, out))
            t += cycle * busiest(step.batch.targets, arms)
            for i, out in results:
                m.on_grasp_result(GraspResult(i, out, t))
    return {"seed": seed, "picked": sum(b.taken for b in world.items), "items": len(world.items),
            "stops": len(batches), "per_stop": round(float(np.mean(batches or [0])), 1), "rear": memory, "wrong_type": wrong_type, "false_grasps": false_grasps,
            "minutes": round(t / 60, 1), "finished": m.mode == Mode.DONE,
            "max_y": round(float(np.max(np.array(trail)[:, 1])), 2),
            "post_gap": None if not posts else round(float(rover.min_post), 2), "errors": errors}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--seeds", type=int, nargs="+", default=[0])
    p.add_argument("--model")
    p.add_argument("--conf", type=float, default=0.2)
    p.add_argument("--length", type=float, default=5.0, help="sidewalk length, m")
    p.add_argument("--butts", type=int, default=10)
    p.add_argument("--other", type=int, default=0, help="cans, bottles, caps and so on")
    p.add_argument("--groups", type=int, default=0, help="gather the butts in this many groups")
    p.add_argument("--arms", type=int, default=2, choices=(1, 2, 4), help="4 adds the two rear arms")
    p.add_argument("--share", action="store_true", help="plan stops with crew.py so that every arm has work")
    p.add_argument("--scan-first", action="store_true", help="drive all lanes once before the first pick")
    p.add_argument("--post", action="store_true", help="put a post on the sidewalk")
    p.add_argument("--mount-deg", type=float, default=0.15, help="camera mounting error, one sigma")
    p.add_argument("--out", type=Path)
    p.add_argument("--shot", type=Path)
    a = p.parse_args()
    runs = []
    for s in a.seeds:
        t0 = time.time()
        r = run(s, a.model, a.conf, a.length, n=a.butts, posts=[(2.5, 1.0)] if a.post else (), shot=a.shot, mount_deg=a.mount_deg,
                n_other=a.other, arms=a.arms, groups=a.groups, share=a.share, scan_first=a.scan_first)
        print({k: v for k, v in r.items() if k != "errors"}, f"{time.time() - t0:.0f}s", flush=True)
        runs.append(r)
    e = np.array([x for r in runs for x in r["errors"]])
    if len(e):
        q = np.percentile(e, [50, 95], axis=0)
        print("butts: xy mm, z mm, yaw deg  median", np.round(q[0] * [1000, 1000, 1], 1), " p95", np.round(q[1] * [1000, 1000, 1], 1))
    if a.out:
        a.out.write_text(json.dumps(runs))


if __name__ == "__main__":
    main()
