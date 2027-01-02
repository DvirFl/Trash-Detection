"""What the detector takes each kind of item for, in frames rendered by garbage_sim. Every item has a kind and `is_trash`."""
import argparse
import json
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import cv2
import numpy as np

from rover_vision.camera import Camera
from rover_vision.detect import FarNear, OnnxObbDetector, near_row
from rover_vision.localize import on_rover
from rover_vision.types import BUTT


def owner(box, items, pad=6) -> int | None:
    """The item whose place in the picture holds the middle of the box, the nearest one if there are several."""
    c, best = box.mean(0), None
    for k, i in enumerate(items):
        x0, y0, x1, y1 = i["bbox"]
        if x0 - pad <= c[0] <= x1 + pad and y0 - pad <= c[1] <= y1 + pad:
            d = np.hypot(c[0] - (x0 + x1) / 2, c[1] - (y0 + y1) / 2)
            best = (d, k) if best is None or d < best[0] else best
    return None if best is None else best[1]


def look(job):
    """[(item or None, label, confidence)] of one frame."""
    folder, meta, f, model, conf, two_scales = job
    cv2.setNumThreads(1)
    T = np.array(f["T_base_cam"])
    cam = Camera(meta["width"], meta["height"], f["K"][0][0], T[:3, :3], T[:3, 3])
    detect = OnnxObbDetector(model, conf, threads=1)
    if two_scales:
        detect = FarNear(detect, near_row(cam))
    with np.load(folder / f["depth"]) as z:
        depth = z[z.files[0]]
    return [(owner(d.corners, f["items"]), d.label, d.confidence) for d in detect(cv2.imread(str(folder / f["image"])))
            if not on_rover(cam, depth, d)]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("frames", type=Path)
    p.add_argument("--model", default="models/litter.onnx")
    p.add_argument("--conf", type=float, nargs="+", default=[0.1, 0.25, 0.5])
    p.add_argument("--far-near", action="store_true", help="the two-scale detector for full-resolution pictures")
    p.add_argument("--workers", type=int, default=4)
    a = p.parse_args()
    meta = json.loads((a.frames / "frames.json").read_text())
    with ProcessPoolExecutor(a.workers) as pool:
        found = list(pool.map(look, [(a.frames, meta, f, a.model, min(a.conf), a.far_near) for f in meta["frames"]]))
    total = Counter(i["kind"] for f in meta["frames"] for i in f["items"])
    trash = {i["kind"]: i["is_trash"] for f in meta["frames"] for i in f["items"]}
    for conf in a.conf:
        butt, other, none = defaultdict(set), defaultdict(set), Counter()
        for n, (f, dets) in enumerate(zip(meta["frames"], found)):
            for k, label, c in dets:
                if c < conf:
                    continue
                if k is None:
                    none[label == BUTT] += 1
                else:
                    (butt if label == BUTT else other)[f["items"][k]["kind"]].add((n, k))
        print(f"\nconfidence {conf}\n{'kind':18s}{'items':>6s}{'butt':>6s}{'other trash':>12s}")
        for kind in sorted(total, key=lambda q: (not trash[q], q)):
            print(f"{kind:18s}{total[kind]:6d}{len(butt[kind]):6d}{len(other[kind] - butt[kind]):12d}{'' if trash[kind] else '   not trash'}")
        right = sum(len(v) for k, v in butt.items() if k.startswith("butt"))
        wrong = sum(len(v) for k, v in butt.items() if not k.startswith("butt")) + none[True]
        print(f"bare ground: {none[True]} butts, {none[False]} other. Butts found {right}/{sum(n for k, n in total.items() if k.startswith('butt'))}, "
              f"{right}/{right + wrong} of the things called butt are butts")


if __name__ == "__main__":
    main()
