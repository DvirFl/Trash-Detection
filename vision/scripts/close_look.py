"""How much a closer second look helps to tell trash from nature, and the weights for trust.py.

The close look is a zoomed crop from the full photo, so it has more pixels but the same angle and light. A real arm
camera also changes the angle. Scores come from five-fold cross-validation over photos; the saved weights use all of them.
"""
import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import cv2
import evaluate
import numpy as np
from tradeoff import NATURAL, backgrounds

from rover_vision.trust import Trust, close_score, fit, logit


def work(ph):
    """(mast score, close score, 1 if on trash, pixels gained) for each detection."""
    img, boxes = evaluate.load(ph)
    dets = sorted(evaluate.det(img), key=lambda d: -d.confidence)
    rows = evaluate.match(dets, ph["labels"], boxes)
    full, s = cv2.imread(ph["path"]), None
    s = full.shape[1] / img.shape[1]
    return [(d.confidence, close_score(evaluate.det, full, d.centre * s, max(np.ptp(d.corners, 0)) * s), int(r[5]), s)
            for d, r in zip(dets, rows) if d.confidence >= 0.1]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--model", required=True)
    p.add_argument("--photos", type=Path, required=True)
    p.add_argument("--taco", type=Path, required=True)
    p.add_argument("--jobs", type=int, default=4)
    p.add_argument("--save", type=Path, help="write the weights here, next to the model")
    a = p.parse_args()
    ground = backgrounds(a.taco)
    photos = [x for x in json.loads(a.photos.read_text()) if x["split"] == "test" and ground.get(x["stem"], set()) & NATURAL]
    with ProcessPoolExecutor(a.jobs, initializer=evaluate.start, initargs=(a.model,)) as pool:
        found = list(pool.map(work, photos))
    rows = np.array([r for f in found for r in f])
    fold = np.array([i % 5 for i, f in enumerate(found) for _ in f])
    y, X = rows[:, 2], logit(rows[:, :2])
    p1, p2 = np.zeros(len(y)), np.zeros(len(y))
    for k in range(5):
        for out, cols in ((p1, [0]), (p2, [0, 1])):
            w = fit(X[fold != k][:, cols], y[fold != k])
            out[fold == k] = 1 / (1 + np.exp(-(w[0] + X[fold == k][:, cols] @ w[1:])))
    print(f"{len(y)} detections at 0.1 or more in {len(photos)} photos, {y.mean():.0%} on trash, zoom {np.median(rows[:, 3]):.1f} (median)")
    print("share of the trash detections kept    wrong of 100: mast only   with close look")
    for keep in (0.9, 0.75, 0.5, 0.33, 0.2):
        bad = []
        for p in (p1, p2):
            limit = np.quantile(p[y == 1], 1 - keep)
            bad.append(100 * (1 - y[p >= limit].mean()))
        print(f"{keep:36.0%}  {bad[0]:22.0f}  {bad[1]:16.0f}")
    t = Trust(tuple(fit(X[:, :1], y)), tuple(fit(X, y)))
    print("weights", t)
    if a.save:
        t.save(a.save)


if __name__ == "__main__":
    main()
