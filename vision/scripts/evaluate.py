"""Score a detector on whole real photos, shrunk so that butts appear as large as from the mast camera.

A hit is a detection whose centre lies on the butt, because that is what the gripper needs.
"""
import argparse
import json
import tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import cv2
import numpy as np

from rover_vision.detect import OnnxObbDetector

MAST_BUTT_PX = 45                    # a 27 mm butt about 0.9 m from the mast camera


def length(b):
    return max(np.linalg.norm(b[0] - b[1]), np.linalg.norm(b[1] - b[2]))


def angle(b):
    e = b[1] - b[0] if np.linalg.norm(b[1] - b[0]) > np.linalg.norm(b[2] - b[1]) else b[2] - b[1]
    return np.arctan2(e[1], e[0])


def load(photo):
    """Shrunk photo and boxes. The shrunk photo is cached, since full photos take long to decode."""
    boxes = [np.array(b) for b in photo["boxes"]]
    s = MAST_BUTT_PX / np.median([length(b) for b in boxes]) if boxes else 1920 / max(photo["size"])
    s = min(1.0, s)
    boxes = [b * s for b in boxes]
    small = Path(tempfile.gettempdir()) / "butt_eval" / f"{photo['stem']}_{s:.4f}.png"
    if small.exists():
        return cv2.imread(str(small)), boxes
    img = cv2.imread(photo["path"])
    if list(img.shape[1::-1]) != list(photo["size"]):
        img = cv2.imread(photo["path"], cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION)
    img = cv2.resize(img, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
    small.parent.mkdir(exist_ok=True)
    cv2.imwrite(str(small), img)
    return img, boxes


def match(dets, boxes):
    """(confidence, hit, centre error / butt length, angle error) per detection, best first."""
    left, rows = list(range(len(boxes))), []
    for d in sorted(dets, key=lambda d: -d.confidence):
        hit = next((i for i in left if cv2.pointPolygonTest(
            (boxes[i].mean(0) + (boxes[i] - boxes[i].mean(0)) * 1.2).astype(np.float32), tuple(d.centre), False) >= 0), None)
        if hit is None:
            rows.append((d.confidence, 0, np.nan, np.nan))
            continue
        left.remove(hit)
        b = boxes[hit]
        da = (angle(d.corners) - angle(b) + np.pi / 2) % np.pi - np.pi / 2
        rows.append((d.confidence, 1, np.linalg.norm(d.centre - b.mean(0)) / length(b), abs(np.degrees(da))))
    return rows


def start(model):
    global det
    cv2.setNumThreads(1)
    det = OnnxObbDetector(model, conf=0.05, threads=1)


def score(ph):
    img, boxes = load(ph)
    dets = sorted(det(img), key=lambda d: -d.confidence)
    rows, crops = match(dets, boxes), []
    for d, x in zip(dets, rows):
        if not x[1]:
            x0, y0 = np.maximum(d.centre - 60, 0).astype(int)
            crops.append((d.confidence, ph["stem"], img[y0:y0 + 120, x0:x0 + 120]))
    return rows, img.shape[0] * img.shape[1] / 1e6, crops


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--model", required=True)
    p.add_argument("--photos", type=Path, required=True, help="photos.json from prepare_data.py")
    p.add_argument("--split", default="test")
    p.add_argument("--jobs", type=int, default=4)
    p.add_argument("--sheet", type=Path, help="save crops of the strongest false alarms")
    a = p.parse_args()
    photos = [p for p in json.loads(a.photos.read_text()) if p["split"] == a.split]
    rows, n, mpx, crops = [], 0, 0.0, []
    with ProcessPoolExecutor(a.jobs, initializer=start, initargs=(a.model,)) as pool:
        for r, size, false in pool.map(score, photos):
            rows += r; mpx += size; crops += false
    n = sum(len(ph["boxes"]) for ph in photos)
    r = np.array(rows, float)
    print(f"{a.split}: {len(photos)} photos, {sum(bool(p['boxes']) for p in photos)} with butts, {n} butts, {mpx:.0f} Mpx")
    print("conf  recall  precision  false alarms per Mpx")
    for c in (0.1, 0.15, 0.2, 0.25, 0.3, 0.4, 0.5, 0.6):
        k = r[r[:, 0] >= c]
        print(f"{c:.2f}  {k[:, 1].sum() / n:6.2f}  {k[:, 1].mean() if len(k) else 0:9.2f}  {(k[:, 1] == 0).sum() / mpx:6.2f}")
    o = r[np.argsort(-r[:, 0])]
    tp = np.cumsum(o[:, 1]); prec = tp / np.arange(1, len(o) + 1)
    prec = np.maximum.accumulate(prec[::-1])[::-1]
    print(f"average precision {float(np.sum(np.diff(np.r_[0, tp / n]) * prec)):.3f}")
    h = r[(r[:, 1] == 1) & (r[:, 0] >= 0.25)]
    if len(h):
        print("centre error / butt length, angle error deg: median", np.round(np.median(h[:, 2:4], 0), 2),
              "p95", np.round(np.percentile(h[:, 2:4], 95, 0), 2))
    if a.sheet and crops:
        crops.sort(key=lambda c: -c[0])
        out = []
        for conf, stem, c in crops[:24]:
            t = np.zeros((240, 240, 3), np.uint8)
            c = cv2.resize(c, None, fx=2, fy=2)
            t[:c.shape[0], :c.shape[1]] = c
            out.append(cv2.putText(t, f"{stem} {conf:.2f}", (4, 232), 0, 0.5, (0, 255, 255), 1))
        out += [np.zeros((240, 240, 3), np.uint8)] * (-len(out) % 6)
        cv2.imwrite(str(a.sheet), np.vstack([np.hstack(out[i:i + 6]) for i in range(0, len(out), 6)]))


if __name__ == "__main__":
    main()
