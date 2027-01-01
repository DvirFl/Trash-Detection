"""How often is a butt found up close, and how well centred? Real photos, as a camera 15 cm away would see them, with a wrong start.

Compares the outline finder with the litter detector, as photographed and with hard sun and the jaws' shadow drawn in.
"""
import argparse
import json
import zlib
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import cv2
import numpy as np

import evaluate as ev
from rover_vision.outline import Follow, find
from rover_vision.types import BUTT

LENGTH = 27.0                        # mm, assumed for every butt


def light(img, boxes, sun, shadow, rng, led=0.0):
    """Overexposed and warmer; two blades' shadows and sometimes the hand's edge across each butt; `led` lifts the shadows."""
    x = (img.astype(np.float32) / 255) ** 2.2
    if sun:
        x *= np.array([1.35, 1.5, 1.6], np.float32)
    if shadow:
        m = np.zeros(img.shape[:2], np.uint8)
        for b in boxes:
            L, c, a = ev.length(b), b.mean(0), rng.uniform(0, np.pi)
            u = np.array([np.cos(a), np.sin(a)])
            n = np.array([-u[1], u[0]])
            for off in rng.uniform(-.8, .8, 2):
                p = c + n * off * L
                cv2.line(m, tuple(map(int, p - u * 3 * L)), tuple(map(int, p + u * 1.5 * L)), 1, max(1, int(.15 * L)))
            if rng.random() < .5:
                p = c + n * rng.uniform(-.4, .4) * L
                cv2.fillPoly(m, [np.array([p - u * 6 * L, p + u * 6 * L, p + u * 6 * L + n * 8 * L, p - u * 6 * L + n * 8 * L]).astype(np.int32)], 1)
        x *= (1 - 0.75 * (1 - led) * cv2.GaussianBlur(m.astype(np.float32), (0, 0), 1.5))[..., None]
    return (np.clip(x, 0, 1) ** (1 / 2.2) * 255).astype(np.uint8)


def one(job):
    photo, sun, shadow, led, off, pixels = job
    ev.MAST_BUTT_PX = pixels
    img, boxes = ev.load(photo)
    butts = [b for k, b in zip(photo["labels"], boxes) if k == BUTT]
    rng = np.random.default_rng(zlib.crc32(photo["stem"].encode()))
    img = light(img, butts, sun, shadow, rng, led)
    dets = [d for d in ev.det(img) if d.label == BUTT]
    ev.MAST_BUTT_PX = 45
    far, small = ev.load(photo)
    small = [b for k, b in zip(photo["labels"], small) if k == BUTT]
    far = [d.centre for d in ev.det(far) if d.confidence > 0.2 and d.label == BUTT]
    rows = []
    for b, tiny in zip(butts, small):
        L, c, yaw = ev.length(b), b.mean(0), ev.angle(b)
        mm = L / LENGTH
        a, r = rng.uniform(0, 2 * np.pi), off * np.sqrt(rng.random())
        start = c + r * mm * np.array([np.cos(a), np.sin(a)])

        def err(at, angle):
            d = (at - c) / mm
            turn = (angle - yaw + np.pi / 2) % np.pi - np.pi / 2
            return abs(d @ [np.cos(yaw), np.sin(yaw)]), abs(d @ [-np.sin(yaw), np.cos(yaw)]), abs(np.degrees(turn))
        near = [d for d in dets if np.linalg.norm(d.centre - start) < (off + 5) * mm]
        d = max(near, key=lambda d: d.confidence, default=None)
        o = find(img, start, mm)
        rows.append((L, d.confidence if d else 0.0, *(err(d.centre, ev.angle(d.corners)) if d else (99,) * 3),
                     o.score if o else 0.0, *(err(o.centre, o.yaw) if o else (99,) * 3),
                     min((np.linalg.norm(f - tiny.mean(0)) for f in far), default=99) < 0.5 * ev.length(tiny)))
    return rows


def descend(job):
    """Follow each butt through 12 pictures while the camera comes 20 % closer, moves and turns a little, and the jaws' shadow sweeps across."""
    photo, sun, shadow, led, _, pixels = job
    ev.MAST_BUTT_PX = pixels
    img, boxes = ev.load(photo)
    rng, out = np.random.default_rng(zlib.crc32(photo["stem"].encode())), []
    for b in [b for k, b in zip(photo["labels"], boxes) if k == BUTT]:
        mm, c = ev.length(b) / LENGTH, b.mean(0)
        if ev.length(b) < 40:
            continue
        way, turn, n = rng.uniform(-10, 10, 2) * mm, rng.uniform(-10, 10), 320
        a, blades, follow, errors, like = rng.uniform(0, np.pi), rng.uniform(-15, 15, 2), None, [], []
        for k in range(12):
            t = k / 11
            z = (1 / 1.2 + (1 - 1 / 1.2) * t) * 4.4 / mm                          # px per photo px: 3.7 to 4.4 px per mm
            M = cv2.getRotationMatrix2D(tuple(map(float, c)), turn * t, z)
            M[:, 2] += n - c + way * (1 - t) * z
            view = cv2.warpAffine(img, M, (2 * n, 2 * n), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
            view = cv2.blur(view, (3, 1))
            x = (view.astype(np.float32) / 255) ** 2.2 * (np.array([1.35, 1.5, 1.6], np.float32) if sun else 1) * rng.uniform(0.92, 1.08)
            at = M @ [*c, 1]
            if shadow:
                m, u = np.zeros(view.shape[:2], np.uint8), np.array([np.cos(a), np.sin(a)])
                for off in blades:                                                 # the shadow comes closer as the jaws come down
                    p = at + np.array([-u[1], u[0]]) * (off + 20 * (1 - t) - 5) * 4
                    cv2.line(m, tuple(map(int, p - u * 300)), tuple(map(int, p + u * 200)), 1, 16)
                x *= (1 - .75 * (1 - led) * cv2.GaussianBlur(m.astype(np.float32), (0, 0), 2))[..., None]
            view = np.clip((np.clip(x, 0, 1) ** (1 / 2.2)) * 255 + rng.normal(0, 3, view.shape), 0, 255).astype(np.uint8)
            scale = z * mm
            if follow is None:
                follow, last = Follow(view, at, scale), at
                continue
            guess = last - way * z / 11 + rng.normal(0, 1.0, 2) * scale             # the arm knows its own movement to about 1 mm
            last, s = follow.update(view, guess, scale)
            errors.append(np.linalg.norm(last - at) / scale)
            like.append(s)
        out.append((errors[-1], max(errors), min(like)))
    return out


def report(name, R):
    far_sure = (R[:, 5] > 0.2) | (R[:, 1] < 0.1)               # the outline if it is clear or the detector is not
    both = np.where(far_sure[:, None], R[:, 5:9], R[:, 1:5])
    for who, T, lim in (("detector", R[:, 1:5], 0.05), ("outline", R[:, 5:9], 0.0), ("both", both, 0.0)):
        e = T[T[:, 0] > lim][:, 1:]
        good = (e[:, 1] < 3) & (e[:, 0] < 7)
        print(f"{name}{who:10}of {len(R)}: right {good.sum() / len(R):4.0%}, wrong {(~good).sum() / len(R):4.0%}, no answer {1 - len(e) / len(R):4.0%}; "
              f"of the right ones 95% within {np.percentile(e[good, 1], 95):.1f} mm across, {np.percentile(e[good, 2], 95):.0f} deg", flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--model", default="models/litter.onnx")
    p.add_argument("--photos", type=Path, required=True)
    p.add_argument("--split", default="test")
    p.add_argument("--off", type=float, default=15.0, help="mm, how wrong the start may be")
    p.add_argument("--pixels", type=int, default=120, help="length of a butt in the picture")
    p.add_argument("--jobs", type=int, default=4)
    a = p.parse_args()
    cv2.setNumThreads(0)
    photos = [x for x in json.loads(a.photos.read_text()) if x["split"] == a.split and BUTT in x["labels"]]
    with ProcessPoolExecutor(a.jobs, initializer=ev.start, initargs=(a.model,)) as pool:
        for name, sun, shadow, led in (("as taken", 0, 0, 0), ("sun and shadow", 1, 1, 0), ("the same with LED ring", 1, 1, 0.5)):
            R = np.array([r for rs in pool.map(one, [(x, sun, shadow, led, a.off, a.pixels) for x in photos]) for r in rs])
            R = R[R[:, 0] >= 40]
            for part, P in (("all", R), ("seen from the mast", R[R[:, 9] > 0])):
                report(f"{name:24}{part:20}", P)

        for name, sun, shadow, led in (("as taken", 0, 0, 0), ("sun and moving shadow", 1, 1, 0), ("the same with LED ring", 1, 1, 0.5)):
            e = np.array([r for rs in pool.map(descend, [(x, sun, shadow, led, a.off, a.pixels) for x in photos]) for r in rs])
            print(f"{name:24}followed down: {(e[:, 1] < 3).mean():4.0%} of {len(e)} never off by 3 mm, last error median {np.median(e[:, 0]):.1f} mm, "
                  f"95% {np.percentile(e[:, 0], 95):.1f} mm, lowest likeness when kept {np.percentile(e[e[:, 1] < 3, 2], 5):.2f}", flush=True)


if __name__ == "__main__":
    main()
