"""Score a detector on whole real photos, shrunk so that butts appear as large as from the mast camera.

A hit is a detection whose centre lies on the butt, because that is what the gripper needs.
"""
import argparse
import json
import tempfile
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import cv2
import numpy as np

from rover_vision.detect import OnnxObbDetector
from rover_vision.types import BUTT, LABELS

MAST_BUTT_PX = 45                    # a 27 mm butt about 0.9 m from the mast camera


def length(b):
    return max(np.linalg.norm(b[0] - b[1]), np.linalg.norm(b[1] - b[2]))


def angle(b):
    e = b[1] - b[0] if np.linalg.norm(b[1] - b[0]) > np.linalg.norm(b[2] - b[1]) else b[2] - b[1]
    return np.arctan2(e[1], e[0])


def load(photo):
    """Shrunk photo and boxes. The shrunk photo is cached, since full photos take long to decode."""
    boxes = [np.array(b) for b in photo["boxes"]]
    butts = [length(b) for k, b in zip(photo["labels"], boxes) if k == BUTT]
    s = MAST_BUTT_PX / np.median(butts) if butts else 1.0
    s = min(1.0, s)
    boxes = [b * s for b in boxes]
    small = Path(tempfile.gettempdir()) / "litter_eval" / f"{photo['stem']}_{s:.4f}.png"
    if small.exists():
        return cv2.imread(str(small)), boxes
    img = cv2.imread(photo["path"])
    img = cv2.resize(img, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
    small.parent.mkdir(exist_ok=True)
    cv2.imwrite(str(small), img)
    return img, boxes


def match(dets, labels, boxes):
    """(confidence, found label, true label or "", centre error / length, angle error, centre is on some item), best first.
    The last one tells a box on half a bottle, which is still trash, from a box on a stone."""
    left, rows = list(range(len(boxes))), []
    for d in sorted(dets, key=lambda d: -d.confidence):
        near = [i for i in left if cv2.pointPolygonTest(
            (boxes[i].mean(0) + (boxes[i] - boxes[i].mean(0)) * 1.2).astype(np.float32), tuple(d.centre), False) >= 0
            and 0.25 < cv2.contourArea(d.corners.astype(np.float32)) / max(cv2.contourArea(boxes[i].astype(np.float32)), 1) < 4]
        if not near:
            on = any(cv2.pointPolygonTest(b.astype(np.float32), tuple(d.centre), False) >= 0 for b in boxes)
            rows.append((d.confidence, d.label, "", np.nan, np.nan, on))
            continue
        i = min(near, key=lambda i: (labels[i] != d.label, np.linalg.norm(boxes[i].mean(0) - d.centre)))
        left.remove(i)
        b = boxes[i]
        da = (angle(d.corners) - angle(b) + np.pi / 2) % np.pi - np.pi / 2
        rows.append((d.confidence, d.label, labels[i], np.linalg.norm(d.centre - b.mean(0)) / length(b), abs(np.degrees(da)), True))
    return rows


def start(model):
    global det
    cv2.setNumThreads(1)
    det = OnnxObbDetector(model, conf=0.05, threads=1)


def score(ph):
    img, boxes = load(ph)
    return match(det(img), ph["labels"], boxes), img.shape[0] * img.shape[1] / 1e6


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--model", required=True)
    p.add_argument("--photos", type=Path, required=True, help="photos.json from prepare_data.py")
    p.add_argument("--split", default="test")
    p.add_argument("--conf", type=float, default=0.2)
    p.add_argument("--limit", type=int, help="score only the first photos")
    p.add_argument("--jobs", type=int, default=4)
    a = p.parse_args()
    photos = [x for x in json.loads(a.photos.read_text()) if x["split"] == a.split][:a.limit]
    rows, mpx = [], 0.0
    with ProcessPoolExecutor(a.jobs, initializer=start, initargs=(a.model,)) as pool:
        for r, size in pool.map(score, photos):
            rows += r; mpx += size
    true = Counter(k for x in photos for k in x["labels"])
    print(f"{a.split}: {len(photos)} photos, {sum(true.values())} items, {mpx:.0f} Mpx")
    for c in (0.1, 0.2, 0.3, 0.5):
        k = [r for r in rows if r[0] >= c]
        hit = [r for r in k if r[2]]
        print(f"conf {c}: any litter found {len(hit) / sum(true.values()):.2f}, detections on litter {len(hit) / max(len(k), 1):.2f}, "
              f"type right when found {np.mean([r[1] == r[2] for r in hit] or [0]):.2f}")
    k = [r for r in rows if r[0] >= a.conf]
    print(f"at {a.conf}:  type  items  found  found with right type  precision  usual mix-up")
    for t in LABELS:
        if true[t]:
            hit = [r for r in k if r[2] == t]
            wrong = Counter(r[1] for r in hit if r[1] != t).most_common(1)
            n = sum(r[1] == t for r in hit)
            print(f"{t:15s}{true[t]:5d}  {len(hit) / true[t]:.2f}  {n / true[t]:.2f}  "
                  f"{n / max(1, sum(r[1] == t for r in k)):.2f}  {wrong}")
    e = np.array([r[3:5] for r in k if r[1] == r[2]], float)
    if len(e):
        print("centre error / length, angle error deg: median", np.median(e, 0).round(2), "p95", np.percentile(e, 95, 0).round(2))


if __name__ == "__main__":
    main()
