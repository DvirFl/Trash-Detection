"""One picture or several? The cart rolls up to litter in simulated streets, with a picture every 10 cm, and the map averages what the detector says.

For each limit: butts found, and false alarms per butt found. Needs garbage_sim.
"""
import argparse
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import cv2
import numpy as np

from rover_vision.camera import Camera
from rover_vision.detect import OnnxObbDetector
from rover_vision.garbage_map import GarbageMap
from rover_vision.localize import localize, on_rover, plausible
from rover_vision.types import BUTT

os.environ.setdefault("MUJOCO_GL", "egl")
sys.path[:0] = [str(Path(__file__).parents[2] / p) for p in ("sim", "arms")]
STEP, SIGHT = .10, 1.15                                      # m between pictures, and how far ahead of base_link they count


def street(job):
    """([(confidence in the last picture, average, kind or None)], butts that lie there)"""
    import mujoco
    from garbage_sim import dataset
    from garbage_sim import street as streets
    from garbage_sim.render import Camera as View
    seed, model, pictures = job
    cv2.setNumThreads(1)
    detect, s = OnnxObbDetector(model, .05, threads=1), streets.make(seed)
    m, d = s.model, s.data
    base = d.body("base_link")
    a = m.jnt_qposadr[next(j for j in range(m.njnt) if m.jnt_type[j] == 0 and m.body_rootid[m.jnt_bodyid[j]] == m.body_rootid[m.body("base_link").id])]
    end, ahead = d.qpos[a:a + 3].copy(), base.xmat.reshape(3, 3)[:, 0] * [1, 1, 0]
    found = GarbageMap(patient=True, gate=.03, odom_std=.003)
    for k in range(pictures):
        d.qpos[a:a + 3] = end - ahead * STEP * (pictures - 1 - k)
        mujoco.mj_forward(m, d)
        view, T = View(m, 1920, 1440), np.eye(4)
        K, W = view.matrices(d, dataset.CAMERA)
        T[:3, :3], T[:3, 3] = base.xmat.reshape(3, 3), base.xpos
        image, depth = view.rgb(d, dataset.CAMERA)[..., ::-1].copy(), view.depth(d, dataset.CAMERA)
        items = dataset._labels(s, view.body_ids(d, dataset.CAMERA), T)
        view.close()
        C = np.linalg.inv(T) @ W
        cam = Camera(1920, 1440, K[0][0], C[:3, :3], C[:3, 3])
        targets = [t for q in detect(image) if q.label == BUTT and not on_rover(cam, depth, q)
                   and plausible(t := localize(cam, q, depth)) and np.hypot(*t.position[:2]) < SIGHT]

        def visible(p, cam=cam, z=float(np.median([i["position"][2] for i in items]))):
            px = cam.project(np.column_stack([p, np.full(len(p), z)]))[0]
            return ((px > 20) & (px < [1900, 1420])).all(1) & (np.hypot(*np.transpose(p)) < SIGHT)
        seen = {t.id: g.confidence for t, g in found.observe((*T[:2, 3], np.arctan2(T[1, 0], T[0, 0])), targets, visible, k)}
    near = [i for i in items if i["bbox"] and np.hypot(*i["position"][:2]) < SIGHT]
    places = np.array([(T @ [*i["position"], 1])[:2] for i in near])
    out, taken = [], set()
    for t in sorted(found.tracks.values(), key=lambda t: -t.average):
        gap = np.linalg.norm(places - t.xy, axis=1)
        k = int(gap.argmin())
        kind = near[k]["kind"] if gap[k] < .03 and k not in taken else None
        taken |= {k} if kind else set()
        out.append((seen.get(t.id, 0.0), t.average, kind))
    return out, sum(i["label"] == BUTT for i in near)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--model", default="models/litter.onnx")
    p.add_argument("--streets", type=int, default=16)
    p.add_argument("--first", type=int, default=3000, help="first seed")
    p.add_argument("--pictures", type=int, default=7)
    a = p.parse_args()
    with ProcessPoolExecutor(4) as pool:
        got = list(pool.map(street, [(a.first + k, a.model, a.pictures) for k in range(a.streets)]))
    rows, butts = [r for g, _ in got for r in g], sum(n for _, n in got)
    real = np.array([bool(k and k.startswith("butt")) for *_, k in rows])
    print(f"{butts} butts in {a.streets} streets")
    for name, c in (("last picture only", 0), (f"average of {a.pictures}", 1)):
        s = np.array([r[c] for r in rows])
        for share in (.6, .7, .8, .9):
            best = np.sort(s[real])[::-1]
            n = int(np.ceil(share * butts))
            if n > len(best) or best[n - 1] <= 0:
                print(f"{name:18s} never finds {share:.0%}")
                continue
            limit = best[n - 1]
            print(f"{name:18s} limit {limit:.2f}: {(s[real] >= limit).sum() / butts:.0%} of butts, {(s[~real] >= limit).sum() / (s[real] >= limit).sum():.2f} false alarms per butt")


if __name__ == "__main__":
    main()
