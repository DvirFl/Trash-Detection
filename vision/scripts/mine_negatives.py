"""Add training tiles around the detector's false alarms on the training photos."""
import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import cv2
import numpy as np
from evaluate import load, match
from prepare_data import TILE, write

from rover_vision.detect import OnnxObbDetector


def start(model, conf):
    global det
    cv2.setNumThreads(1)
    det = OnnxObbDetector(model, conf, threads=1)


def mine(ph, per_photo=6):
    img, boxes = load(ph)
    dets = sorted(det(img), key=lambda d: -d.confidence)
    false = [d for d, r in zip(dets, match(dets, boxes)) if not r[1]][:per_photo]
    pad = [max(0, TILE - s) for s in img.shape[:2]]
    img = cv2.copyMakeBorder(img, 0, pad[0], 0, pad[1], cv2.BORDER_CONSTANT, value=(114,) * 3)
    out, used = [], []
    for d in false:
        if any(np.abs(d.centre - u).max() < TILE / 3 for u in used):
            continue                                       # already covered by another tile
        used.append(d.centre)
        x, y = np.clip(d.centre - TILE / 2, 0, [img.shape[1] - TILE, img.shape[0] - TILE]).astype(int)
        keep = [b - [x, y] for b in boxes if (np.abs(b.mean(0) - [x, y] - TILE / 2) < TILE / 2).all()]
        out.append((img[y:y + TILE, x:x + TILE], keep))
    return ph["stem"], out


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--model", required=True)
    p.add_argument("--data", type=Path, required=True, help="dataset folder to extend")
    p.add_argument("--conf", type=float, default=0.15)
    p.add_argument("--jobs", type=int, default=4)
    a = p.parse_args()
    photos = [p for p in json.loads((a.data / "photos.json").read_text()) if p["split"] == "train"]
    n = 0
    with ProcessPoolExecutor(a.jobs, initializer=start, initargs=(a.model, a.conf)) as pool:
        for stem, found in pool.map(mine, photos):
            for j, (img, boxes) in enumerate(found):
                write(a.data, "train", f"hard_{stem}_{j}", img, boxes)
                n += 1
    print("added", n, "tiles from", len(photos), "photos")


if __name__ == "__main__":
    main()
