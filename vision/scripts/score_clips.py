"""Score the detector on clips of the ground filmed with a phone (RECORDING.md).

1. `prepare`: picks sharp frames, joins them into one flat picture of the ground per clip, and runs the detector.
   Writes for each clip the picture with numbered detections, and `truth.json` with those detections as first guesses.
2. Correct `truth.json` by looking at the picture: set "label" of each entry, or "nature" for a false alarm, and add what was missed.
3. `report`: found per frame, found at least once per pass, wrong detections, and litter per square metre.

Locations and sound in the clips are ignored. Nothing is uploaded.
"""
import argparse
import json
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

from rover_vision.detect import OnnxObbDetector

WIDTH = 1920                         # px, the mast camera's picture width
NATURE = "nature"


def warp(H, p):
    return cv2.perspectiveTransform(np.asarray(p, np.float32).reshape(-1, 1, 2), H).reshape(-1, 2)


def frames(clip: Path, every: float):
    """The sharpest frame of each `every` seconds, WIDTH px wide."""
    cap = cv2.VideoCapture(str(clip))
    fps, best, n = cap.get(cv2.CAP_PROP_FPS) or 30.0, None, 0
    while True:
        ok, img = cap.read()
        if ok:
            small = cv2.resize(img, (480, int(480 * img.shape[0] / img.shape[1])))
            sharp = cv2.Laplacian(cv2.cvtColor(small, cv2.COLOR_BGR2GRAY), cv2.CV_32F).var()
            if best is None or sharp > best[0]:
                best = sharp, img
            n += 1
        if best is not None and (not ok or n >= every * fps):
            img = best[1]
            yield cv2.resize(img, (WIDTH, int(WIDTH * img.shape[0] / img.shape[1])), interpolation=cv2.INTER_AREA)
            best, n = None, 0
        if not ok:
            return


def flatten(shape, pitch, hfov=66.0, height=0.77, scale=800.0) -> np.ndarray:
    """Homography from picture to flat ground at `scale` px per metre, for a camera looking `pitch` degrees down."""
    h, w = shape[:2]
    f, t = w / 2 / np.tan(np.radians(hfov / 2)), np.radians(pitch)
    fwd, right = np.array([np.cos(t), 0, -np.sin(t)]), np.array([0, -1.0, 0])
    down = np.cross(fwd, right)
    R = np.column_stack([right, down, fwd])
    K = np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1]])
    to_image = K @ R.T @ np.array([[1, 0, 0], [0, 1, 0], [0, 0, -height]])       # ground (x ahead, y left, 1) -> picture
    flip = np.array([[0, -scale, 0], [-scale, 0, 0], [0, 0, 1.0]])               # x ahead is up, y left is left
    return flip @ np.linalg.inv(to_image)


class Mosaic:
    """Chains frames by matching ground texture after flattening them, as shift and turn only."""

    def __init__(self, scale=800.0):
        self.orb, self.scale = cv2.SIFT_create(3000), scale
        self.last, self.pose = None, np.eye(3)

    def add(self, img, G) -> np.ndarray | None:
        """Picture -> mosaic homography, or None if the frame does not match the one before."""
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        k, d = self.orb.detectAndCompute(gray, None)
        p = warp(G, [q.pt for q in k]) if k else np.zeros((0, 2), np.float32)
        ok = np.linalg.norm(p, axis=1) < 2.0 * self.scale if len(p) else np.zeros(0, bool)
        p, d = p[ok], d[ok] if d is not None else None
        if self.last is not None:
            if d is None or len(d) < 20 or len(self.last[1]) < 20:
                return None
            m = cv2.BFMatcher().knnMatch(d, self.last[1], k=2)
            m = [a for a, b in (x for x in m if len(x) == 2) if a.distance < 0.75 * b.distance]
            if len(m) < 12:
                return None
            A, inside = cv2.estimateAffinePartial2D(p[[a.queryIdx for a in m]], self.last[0][[a.trainIdx for a in m]],
                                                    ransacReprojThreshold=0.01 * self.scale)
            if A is None or inside.sum() < 12 or not 0.85 < np.hypot(A[0, 0], A[1, 0]) < 1.15:
                return None
            turn = A[:, :2] / np.hypot(A[0, 0], A[1, 0])
            good = inside.ravel() > 0
            a, b = p[[x.queryIdx for x in m]][good], self.last[0][[x.trainIdx for x in m]][good]
            step = np.vstack([np.column_stack([turn, np.median(b - a @ turn.T, 0)]), [0, 0, 1]])
            self.pose = self.pose @ step
        self.last = p, d
        return self.pose @ G


@dataclass
class Spot:
    at: np.ndarray                   # mosaic px
    size: float
    votes: dict
    lengths: list                    # mm, long side in each frame
    seen: int = 1


def same(a, b, size, scale):
    return np.linalg.norm(a - b) < max(0.03 * scale, 0.5 * size)


def prepare(a):
    det = OnnxObbDetector(a.model, conf=a.keep)
    for clip in sorted(p for p in a.clips.iterdir() if p.suffix.lower() in (".mp4", ".mov", ".m4v", ".avi", ".mkv")):
        out = a.out / clip.stem
        out.mkdir(parents=True, exist_ok=True)
        mosaic, kept, lost, spots = Mosaic(a.scale), [], 0, []
        for img in frames(clip, a.every):
            H = mosaic.add(img, flatten(img.shape, a.pitch, a.hfov, a.height, a.scale))
            if H is None:
                lost += 1
                continue
            found, seen = [], sight(img.shape, a)
            for d in det(img):
                q = warp(H, d.corners)
                at, size = q.mean(0), float(np.ptp(q, 0).max())
                long = 1000 / a.scale * float(max(np.linalg.norm(q[1] - q[0]), np.linalg.norm(q[2] - q[1])))
                if size > 0.6 * a.scale or cv2.pointPolygonTest(seen, tuple(map(float, d.corners.mean(0))), False) < 0:
                    continue                           # larger than any litter here, or outside the part that counts
                found.append(dict(at=at.tolist(), size=size, label=d.label, confidence=d.confidence))
                near = [s for s in spots if same(s.at, at, max(s.size, size), a.scale)]
                if near:
                    s = min(near, key=lambda s: np.linalg.norm(s.at - at))
                    s.at, s.seen = (s.at * s.seen + at) / (s.seen + 1), s.seen + 1
                    s.lengths.append(long)
                    s.votes[d.label] = s.votes.get(d.label, 0) + d.confidence
                else:
                    spots.append(Spot(at, size, {d.label: d.confidence}, [long]))
            kept.append((img, H, found))
        if not kept:
            print(clip.name, "no usable frames")
            continue
        corners = np.concatenate([warp(H, sight(img.shape, a)) for img, H, _ in kept])
        lo = np.floor(corners.min(0)) - 20
        size = (np.ceil(corners.max(0)) + 20 - lo).astype(int)
        shift, cover = np.array([[1, 0, -lo[0]], [0, 1, -lo[1]], [0, 0, 1.0]]), np.zeros(size[::-1], np.uint8)
        flat = np.zeros((*size[::-1], 3), np.uint8)
        for img, H, _ in kept:                         # the frame that sees a spot from nearest wins: later ones
            view = np.zeros(img.shape[:2], np.uint8)
            cv2.fillConvexPoly(view, sight(img.shape, a).astype(np.int32), 255)
            m = cv2.warpPerspective(view, shift @ H, tuple(int(v) for v in size))
            cv2.warpPerspective(img, shift @ H, tuple(int(v) for v in size), dst=flat, borderMode=cv2.BORDER_TRANSPARENT)
            cover |= m
        flat[cover == 0] = 0
        for n, s in enumerate(spots):
            c = tuple(int(v) for v in s.at - lo)
            cv2.circle(flat, c, int(max(s.size, 20) * 0.8), (0, 0, 255), 2)
            cv2.putText(flat, str(n), (c[0] + 12, c[1] - 12), 0, 0.8, (0, 0, 0), 5)
            cv2.putText(flat, str(n), (c[0] + 12, c[1] - 12), 0, 0.8, (0, 255, 255), 2)
        cv2.imwrite(str(out / "ground.jpg"), flat)
        truth = [dict(n=n, at=(s.at - lo).round().tolist(), label=max(s.votes, key=s.votes.get), seen=s.seen,
                      length=round(float(np.median(s.lengths)), 1), checked=False)
                 for n, s in enumerate(spots)]
        if not (out / "truth.json").exists() or a.overwrite:
            (out / "truth.json").write_text(json.dumps(truth, indent=0))
        (out / "frames.json").write_text(json.dumps(dict(
            scale=a.scale, area=float((cover > 0).sum() / a.scale ** 2), lost=lost,
            frames=[dict(view=(warp(H, sight(i.shape, a)) - lo).tolist(),
                         found=[f | {"at": (np.array(f["at"]) - lo).tolist()} for f in fs]) for i, H, fs in kept])))
        print(f"{clip.name}: {len(kept)} frames joined, {lost} not, {(cover > 0).sum() / a.scale ** 2:.1f} m2, {len(spots)} spots to check")


def sight(shape, a):
    """The part of the picture in which the rover would look for butts: up to `a.sight` m from the lens along the ground."""
    h, w = shape[:2]
    G = np.linalg.inv(flatten(shape, a.pitch, a.hfov, a.height, a.scale))
    top = max(5.0, float(warp(G, [(0, -a.sight * a.scale)])[0, 1]))
    return np.array([[5, top], [w - 5, top], [w - 5, h - 5], [5, h - 5]], np.float32)


def score(folder: Path, limit: float):
    d, truth = json.loads((folder / "frames.json").read_text()), json.loads((folder / "truth.json").read_text())
    items = [t for t in truth if t["label"] != NATURE]
    hits, chances = np.zeros(len(items), int), np.zeros(len(items), int)
    grabs = {}                                         # spots detected at least once: True if trash
    for f in d["frames"]:
        view, found = np.array(f["view"], np.float32), [x for x in f["found"] if x["confidence"] >= limit]
        for i, t in enumerate(items):
            if cv2.pointPolygonTest(view, tuple(map(float, t["at"])), False) >= 0:
                chances[i] += 1
                hits[i] += any(same(np.array(x["at"]), np.array(t["at"]), x["size"], d["scale"]) for x in found)
        for x in found:
            if cv2.pointPolygonTest(view, tuple(map(float, x["at"])), False) < 0:
                continue
            near = [t for t in truth if same(np.array(x["at"]), np.array(t["at"]), x["size"], d["scale"])]
            t = min(near, key=lambda t: np.hypot(*np.subtract(t["at"], x["at"])), default=None)
            key = t["n"] if t else tuple(np.round(np.array(x["at"]) / (0.05 * d["scale"])).astype(int))
            grabs[key] = bool(t and t["label"] != NATURE)
    butt = np.array([t["label"] == "cigarette_butt" for t in items], bool)
    return dict(area=d["area"], items=len(items), butts=int(butt.sum()), unchecked=sum(not t["checked"] for t in truth),
                hits=hits, chances=chances, butt=butt, grabs=len(grabs), wrong=sum(not v for v in grabs.values()))


def report(a):
    folders = sorted(p.parent for p in a.out.glob("*/truth.json"))
    lengths(folders)
    for limit in a.limits:
        rows = [score(f, limit) for f in folders]
        if limit == a.limits[0]:
            for f, r in zip(folders, rows):
                print(f"{f.name}: {r['area']:.1f} m2, {r['items']} items ({r['butts']} butts), {r['items'] / max(r['area'], 1e-6):.1f} per m2"
                      + (f", {r['unchecked']} entries NOT CHECKED" if r["unchecked"] else ""))
        h, c, b = (np.concatenate([r[k] for r in rows]) for k in ("hits", "chances", "butt"))
        line = f"limit {limit}: "
        for name, k in (("all litter", np.ones(len(b), bool)), ("butts", b)):
            k = k & (c > 0)
            if k.any():
                line += f"{name} {h[k].sum() / c[k].sum():.0%} per frame, {(h[k] > 0).mean():.0%} at least once; "
        g, w = sum(r["grabs"] for r in rows), sum(r["wrong"] for r in rows)
        print(line + f"{w} of {g} detected spots are not trash ({100 * w / max(g, 1):.0f} of 100)")


def lengths(folders):
    """Long stubs matter for the needles: there the middle of the butt is no longer on the filter."""
    mm = np.array([t["length"] for f in folders for t in json.loads((f / "truth.json").read_text())
                   if t["label"] == "cigarette_butt" and t.get("length")])
    if len(mm):
        print(f"butt length, flat ground assumed: median {np.median(mm):.0f} mm, 90 % under {np.percentile(mm, 90):.0f} mm, "
              f"longer than 40 mm: {(mm > 40).mean():.0%} of {len(mm)}")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("step", choices=("prepare", "report"))
    p.add_argument("--clips", type=Path)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--model", default="models/litter.onnx")
    p.add_argument("--keep", type=float, default=0.1, help="lowest confidence stored")
    p.add_argument("--limits", type=float, nargs="+", default=[0.1, 0.2, 0.3, 0.5])
    p.add_argument("--every", type=float, default=0.4, help="s between frames")
    p.add_argument("--height", type=float, default=0.77, help="lens above the ground, m")
    p.add_argument("--pitch", type=float, default=50.0, help="degrees down")
    p.add_argument("--hfov", type=float, default=66.0, help="horizontal view of the phone in landscape video, degrees")
    p.add_argument("--sight", type=float, default=0.785, help="m from the lens, along the ground")
    p.add_argument("--scale", type=float, default=800.0, help="mosaic px per m")
    p.add_argument("--overwrite", action="store_true", help="replace a corrected truth.json")
    a = p.parse_args()
    prepare(a) if a.step == "prepare" else report(a)


if __name__ == "__main__":
    main()
