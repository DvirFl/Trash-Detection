"""Real photos as the tip camera would see them: put flat on the ground behind the drawn hand, with hard sun and the hand's shadow.
Cuts out what the outline finder finds, as chips to train and test the butt check.

Half of the photos, chosen by name, are kept for the test. Needs mujoco and arms/models.
"""
import argparse
import json
import os
import zlib
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "egl")
import cv2  # noqa: E402
import evaluate  # noqa: E402
import mujoco  # noqa: E402
import numpy as np  # noqa: E402
from download_data import NATURE, nature_path  # noqa: E402

from rover_vision.butt_check import chip  # noqa: E402
from rover_vision.outline import find  # noqa: E402
from rover_vision.servo import HandCamera  # noqa: E402
from rover_vision.types import BUTT  # noqa: E402

MODELS = Path(__file__).parents[2] / "arms" / "models"
W, H, F = 1920, 1080, 1478.0
TIP, AIM, LENS = .104, .149, (.017, .045)                    # m along the tool: lowest point, where the lens looks; lens along and off the tool
SUNS = [(.5, .3), (-.6, .5), (.2, -.8), (-.3, -.4)]
VIEWS = [("tweezer", .04), ("tweezer", .06), ("needle", .04)]
WRONG = {("u002815", 0), ("u002826", 0), ("u003422", 50), ("u003422", 51)}      # labelled as butts, but are packets and other things


class Hand:
    """A picture of the drawn hand `h` m above the ground, its mask, and its shadow."""

    def __init__(self, hand: str, h: float, sun):
        turn, tilt = np.pi / 2 if hand == "needle" else 0.0, np.arctan2(LENS[1], AIM - LENS[0])
        self.h = h
        self.cam = HandCamera(F, (W / 2, H / 2), (-LENS[1] * np.cos(turn), -LENS[1] * np.sin(turn), TIP - LENS[0]), tilt, turn)
        s = mujoco.MjSpec.from_file(str(MODELS / f"field_arm_{hand}.xml"))
        for g in s.geoms:
            if g.name == "ground":
                g.rgba, g.contype = [0, 0, 0, 0], 0
            if g.name == "camera_0":
                g.pos = [-5, 0, 0]
        for x in list(s.lights):
            s.delete(x)
        r = s.body("fl_roll")                                # x points down the tool, the lens is on the +z side
        r.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_BOX, size=[.001, .25, .25], pos=[TIP + h + .001, 0, 0], rgba=[.5, .5, .5, 1],
                   contype=0, conaffinity=0)
        a = np.array([1, *sun]) / np.linalg.norm([1, *sun])
        r.add_light(name="sun", type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL, pos=list(-a * .6 + [TIP, 0, 0]), dir=list(a), castshadow=True,
                    diffuse=[.8] * 3, ambient=[.25] * 3, specular=[0] * 3)
        v = s.visual
        v.headlight.ambient, v.headlight.diffuse, v.headlight.specular = [.3] * 3, [0] * 3, [0] * 3
        v.global_.offwidth, v.global_.offheight, v.quality.shadowsize, v.map.znear, v.map.shadowclip = W, H, 8192, .002, 1.0
        ahead, up = np.array([np.cos(tilt), 0, -np.sin(tilt)]), np.array([-np.sin(tilt), 0, -np.cos(tilt)])
        q = np.zeros(4)
        mujoco.mju_mat2Quat(q, np.column_stack([np.cross(ahead, up), up, -ahead]).ravel())
        r.add_camera(name="tip", pos=[LENS[0], 0, LENS[1]], quat=q, fovy=np.degrees(2 * np.arctan(H / 2 / F)))
        m = s.compile()
        d = mujoco.MjData(m)
        for j in range(m.njnt):
            if "needle" in m.joint(j).name or "jaw" in m.joint(j).name:
                d.qpos[m.jnt_qposadr[j]] = m.jnt_range[j][1]
        mujoco.mj_forward(m, d)
        o = mujoco.MjvOption()
        o.sitegroup[:] = o.tendongroup[:] = 0
        with mujoco.Renderer(m, H, W) as view:
            view.update_scene(d, "tip", o)
            self.rgb = view.render()[..., ::-1].copy()
            view.enable_segmentation_rendering()
            view.update_scene(d, "tip", o)
            seg = view.render()[..., 0]
        self.mask = ~((seg == m.geom("floor").id) | (seg < 0))
        lit = self.rgb.astype(np.float32).mean(2)
        self.lit = np.clip(lit / np.percentile(lit[~self.mask], 90), 0, 1)[..., None] ** 2.2

    def scale(self):
        """Pixel under the tool, and px per mm there, for the middle of a butt."""
        z = .004 - self.h
        p = self.cam.to_pixel([[0, 0, z], [.001, 0, z], [0, .001, z]])
        return p[0], float(np.linalg.norm(p[1:] - p[0], axis=1).mean())

    def over(self, photo, px, yaw, mm, offset, turn) -> np.ndarray:
        """The photo on the ground: its point px comes to `offset` m from the tool, its direction yaw to `turn`. mm: px per mm in the photo."""
        ground = np.array([[-.05, -.04], [.05, -.04], [.05, .05], [-.05, .05]])
        to = self.cam.to_pixel(np.column_stack([ground, np.full(4, .004 - self.h)])).astype(np.float32)
        c, s = np.cos(turn), np.sin(turn)
        q = (ground - offset) @ np.array([[c, -s], [s, c]]) * [1, -1] * 1000 * mm                    # the photo's y points down
        c, s = np.cos(yaw), np.sin(yaw)
        g = cv2.warpPerspective(photo, cv2.getPerspectiveTransform((q @ np.array([[c, s], [-s, c]]) + px).astype(np.float32), to), (W, H),
                                borderMode=cv2.BORDER_REFLECT).astype(np.float32)
        g = ((g / 255) ** 2.2 * self.lit) ** (1 / 2.2) * 255
        m = cv2.GaussianBlur(self.mask.astype(np.float32), (0, 0), 1)[..., None]
        return np.clip(g * (1 - m) + self.rgb * m, 0, 255).astype(np.uint8)


def shot(hand: Hand, photo, box, seed: int):
    """(chip or None, outline score, is the outline on the box). The hand comes a few mm beside the box, which stands for 20 to 32 mm."""
    r = np.random.default_rng(seed)
    box = np.asarray(box, float)
    at, yaw, mm = box.mean(0), evaluate.angle(box), evaluate.length(box) / r.uniform(20, 32)
    R = int(90 * mm)
    x, y = np.maximum(at.astype(int) - R, 0)
    photo, at, k = photo[y:y + 2 * R, x:x + 2 * R], at - [x, y], min(1, 10 / mm)
    if k < 1:
        photo, at, mm = cv2.resize(photo, None, fx=k, fy=k, interpolation=cv2.INTER_AREA), at * k, mm * k
    off, turn = r.normal(0, .0035, 2), r.normal(0, np.radians(6)) + np.pi * r.integers(2)
    picture, (px, scale) = hand.over(photo, at, yaw, mm, off, turn), hand.scale()
    o = find(picture, px, scale, hand=hand.mask)
    if o is None:
        return None, 0.0, False
    a, b = hand.cam.to_ground([o.centre, o.centre + 3 * np.array([np.cos(o.yaw), np.sin(o.yaw)])], hand.h - .004)
    d, c, s = 1000 * (a - off), np.cos(turn), np.sin(turn)
    wrong = (np.arctan2(*(b - a)[::-1]) - turn + np.pi / 2) % np.pi - np.pi / 2
    right = abs(d @ [c, s]) < 7 and abs(d @ [-s, c]) < 3 and abs(np.degrees(wrong)) < 25
    return chip(picture, o.centre, o.yaw, scale, hand.mask), o.score, bool(right)


def places(photo, butts, r, n=2):
    """Boxes of a butt's size anywhere in a photo, but not on butts."""
    h, w = photo.shape[:2]
    for _ in range(n):
        L, a = np.exp(r.uniform(np.log(45), np.log(250))), r.uniform(0, np.pi)
        c = r.uniform([L, L], [max(w - L, L + 1), max(h - L, L + 1)])
        if all(cv2.pointPolygonTest(np.float32(b), tuple(map(float, c)), True) < -L for b in butts):
            u = np.array([np.cos(a), np.sin(a)]) * L / 2
            v = np.array([-u[1], u[0]]) * .3
            yield np.array([c - u - v, c + u - v, c + u + v, c - u + v])


def work(job) -> list[tuple]:
    """[(kind, test?, photo, chip, right)]"""
    i, kind, name, path, boxes, test = job
    cv2.setNumThreads(1)
    photo = cv2.imread(path)
    if photo is None:
        return []
    if kind == "ground":
        got = [shot(HANDS[(i + k) % len(HANDS)], photo, b, 1000 * i + k) for k, b in enumerate(places(photo, boxes, np.random.default_rng(i)))]
    else:
        got = [shot(HANDS[(i + k) % len(HANDS)], photo, b, 1000 * (i + 977 * j) + k) for j, b in enumerate(boxes) for k in range(6)]
    return [(kind, test, name, c, right) for c, _, right in got if c is not None]


def mistakes(model, path) -> list:
    """What the body camera's detector takes for butts in a photo without any."""
    from rover_vision.detect import OnnxObbDetector
    photo, out = cv2.imread(path), []
    detect = OnnxObbDetector(model, .1, threads=1)
    for s in (1.0, .5) if photo is not None else ():
        small = cv2.resize(photo, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
        out += [d.corners / s for d in detect(small) if d.label == BUTT and evaluate.length(d.corners / s) >= 40]
    return out


def main():
    global HANDS
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--photos", type=Path, required=True, help="photos.json from prepare_data.py")
    p.add_argument("--nature", type=Path, required=True, help="folder of nature photos made by download_data.py")
    p.add_argument("--model", default="models/litter.onnx", help="whose mistakes to collect")
    p.add_argument("--out", type=Path, required=True, help=".npz")
    p.add_argument("--jobs", type=int, default=4)
    p.add_argument("--limit", type=int, default=10 ** 9, help="photos, for a quick try")
    a = p.parse_args()
    jobs = []
    for x in json.loads(a.photos.read_text())[:a.limit]:
        butts = [(j, np.array(b, float)) for j, (k, b) in enumerate(zip(x["labels"], x["boxes"])) if k == BUTT]
        test = bool(zlib.crc32(Path(x["path"]).name.encode()) % 2)
        least = 40 if test else 26                           # px: smaller ones are too blurred to test with
        jobs.append(("butt", x["stem"], x["path"], [b for j, b in butts if evaluate.length(b) >= least and (x["stem"], j) not in WRONG], test))
        jobs.append(("ground", x["stem"], x["path"], [b for _, b in butts], test))
    nature = [(n["id"], str(nature_path(a.nature, n["id"])), n["split"] == "test") for n in json.loads(NATURE.read_text())][:a.limit]
    with ProcessPoolExecutor(a.jobs) as pool:
        found = list(pool.map(mistakes, [a.model] * len(nature), [n[1] for n in nature], chunksize=8))
    for (name, path, test), boxes in zip(nature, found):
        jobs += [("mistake", name, path, boxes, test), ("ground", name, path, [], test)]
    HANDS = [Hand(h, z, s) for s in SUNS for h, z in VIEWS]
    with ProcessPoolExecutor(a.jobs) as pool:                # started after HANDS, so that the workers have it
        rows = [r for rs in pool.map(work, [(i, *j) for i, j in enumerate(j for j in jobs if j[0] == "ground" or j[3])], chunksize=8) for r in rs]
    kind, test, photo, chips, right = zip(*rows)
    np.savez_compressed(a.out, kind=kind, test=test, photo=photo, chips=np.array(chips), right=right)
    for k in ("butt", "ground", "mistake"):
        print(k, "train", sum(q == k and not t for q, t in zip(kind, test)), "test", sum(q == k and t for q, t in zip(kind, test)))


if __name__ == "__main__":
    main()
