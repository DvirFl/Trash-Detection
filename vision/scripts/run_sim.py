"""Closed-loop sidewalk run: search, approach, aim, grasp. Reports coverage and aiming error."""
import argparse
import json
import time
from pathlib import Path

import cv2
import numpy as np

from rover_vision.detect import OnnxObbDetector
from rover_vision.mission import Mission, Mode
from rover_vision.sim import Sidewalk, SimRover, TruthDetector
from rover_vision.types import GraspResult, Outcome


def run(seed=0, model=None, conf=0.25, length=5.0, width=2.0, n=10, posts=(), dt=0.5, max_time=1200,
        half_opening=0.0095, shot=None, mount_deg=0.15):
    world = Sidewalk(length, width, n, posts=posts, seed=seed)
    rover = SimRover(world, (0.0, 0.35, 0.0), seed, mount_deg=mount_deg)
    det = OnnxObbDetector(model, conf) if model else TruthDetector(rover, seed=seed)
    area = [(0, 0), (length, 0), (length, width), (0, width)]
    m = Mission(rover.nominal, det, area)
    t, errors, false_grasps, trail = 0.0, [], 0, []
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
        if step.grasp:
            g = step.grasp
            left = [b for b in world.butts if not b.taken]
            truth = [(np.array(g.position) - rover.truth(b)[0], g.yaw - rover.truth(b)[1], b) for b in left]
            e, dyaw, b = min(truth, key=lambda q: np.linalg.norm(q[0]), default=(np.full(3, 9.0), 0, None))
            dyaw = (dyaw + np.pi / 2) % np.pi - np.pi / 2
            if np.linalg.norm(e[:2]) > 0.03:
                false_grasps += 1
                out = Outcome.MISSED
            else:
                errors.append([np.linalg.norm(e[:2]), abs(e[2]), abs(np.degrees(dyaw))])
                ok = errors[-1][0] < half_opening and errors[-1][1] < 0.012 and errors[-1][2] < 25
                out = Outcome.SUCCESS if ok else Outcome.MISSED
                if ok:
                    world.take(b)
            t += 15                              # assumed arm cycle
            m.on_grasp_result(GraspResult(g.id, out, t))
    return {"seed": seed, "picked": sum(b.taken for b in world.butts), "butts": n, "false_grasps": false_grasps,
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
    p.add_argument("--post", action="store_true", help="put a post on the sidewalk")
    p.add_argument("--mount-deg", type=float, default=0.15, help="camera mounting error, one sigma")
    p.add_argument("--out", type=Path)
    p.add_argument("--shot", type=Path)
    a = p.parse_args()
    runs = []
    for s in a.seeds:
        t0 = time.time()
        r = run(s, a.model, a.conf, a.length, n=a.butts, posts=[(2.5, 1.0)] if a.post else (), shot=a.shot, mount_deg=a.mount_deg)
        print({k: v for k, v in r.items() if k != "errors"}, f"{time.time() - t0:.0f}s", flush=True)
        runs.append(r)
    e = np.array([x for r in runs for x in r["errors"]])
    if len(e):
        q = np.percentile(e, [50, 95], axis=0)
        print("xy mm, z mm, yaw deg  median", np.round(q[0] * [1000, 1000, 1], 1), " p95", np.round(q[1] * [1000, 1000, 1], 1))
    if a.out:
        a.out.write_text(json.dumps(runs))


if __name__ == "__main__":
    main()
