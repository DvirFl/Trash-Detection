"""Compare detections and grasp targets with the true poses in frames rendered by garbage_sim."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from rover_vision.camera import Camera
from rover_vision.detect import OnnxObbDetector
from rover_vision.localize import localize, on_rover, plausible
from rover_vision.types import BUTT


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("frames", type=Path)
    p.add_argument("--model", required=True)
    p.add_argument("--conf", type=float, default=0.25)
    p.add_argument("--threads", type=int, default=0)
    p.add_argument("--sheet", type=Path)
    a = p.parse_args()
    meta = json.loads((a.frames / "frames.json").read_text())
    det = OnnxObbDetector(a.model, a.conf, threads=a.threads)
    stats, errs, sheet = {}, [], []
    for f in meta["frames"]:
        T = np.array(f["T_base_cam"])
        cam = Camera(meta["width"], meta["height"], f["K"][0][0], T[:3, :3], T[:3, 3])
        img = cv2.imread(str(a.frames / f["image"]))
        with np.load(a.frames / f["depth"]) as z:
            depth = z[z.files[0]]
        dets = [d for d in det(img) if not on_rover(cam, depth, d)]
        targets = [t for d in dets if plausible(t := localize(cam, d, depth))]
        truth = [i for i in f["items"] if i["label"] == BUTT and i["visible_pixels"] >= 60]
        s = stats.setdefault(f["scene"], [0, 0, 0])
        s[1] += len(truth)
        used = set()
        for i in truth:
            c = np.array(i["position"])
            d = [np.linalg.norm(np.array(t.position[:2]) - c[:2]) if k not in used else 9 for k, t in enumerate(targets)]
            if d and min(d) < 0.03:
                k = int(np.argmin(d)); used.add(k); t = targets[k]
                s[0] += 1
                floor = c - np.array(t.normal) * 0.0039
                dy = (t.yaw - i["yaw"] + np.pi / 2) % np.pi - np.pi / 2
                errs.append((1000 * np.linalg.norm(np.array(t.position[:2]) - floor[:2]),
                             1000 * abs(t.position[2] - floor[2]), abs(np.degrees(dy)), np.hypot(*c[:2])))
        s[2] += len(targets) - len(used)
        for d in dets:
            cv2.polylines(img, [d.corners.astype(int)], True, (0, 0, 255), 2)
        sheet.append(cv2.resize(img, (640, 480)))
    for k, (hit, n, extra) in stats.items():
        print(f"{k:12s} found {hit}/{n}, false alarms {extra}")
    if errs:
        e = np.array(errs)
        for name, k in (("all", e[:, 3] < 9), ("within 0.7 m", e[:, 3] < 0.7)):
            if k.any():
                print(f"{name}: xy mm, z mm, yaw deg  median {np.median(e[k, :3], 0).round(1)}  p95 {np.percentile(e[k, :3], 95, 0).round(1)}  n={k.sum()}")
    if a.sheet:
        cv2.imwrite(str(a.sheet), np.vstack([np.hstack(sheet[i:i + 3]) for i in range(0, 9, 3)]))


if __name__ == "__main__":
    main()
