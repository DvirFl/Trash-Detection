"""Small camera and drive simulation for closed-loop tests: a sidewalk with butts, distractors, a curb
and posts. Images are plausible, not photoreal: use it for geometry and behaviour, never to score the detector."""
from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

from .camera import BASE_Z, Camera
from .garbage_map import to_base, to_map
from .plan import Command
from .types import BUTT, Detection

RES = 0.0008                         # ground texture, m per pixel


@dataclass
class Item:
    xy: np.ndarray
    yaw: float
    length: float
    taken: bool = False
    width: float = 0.0078
    height: float = 0.0078
    label: str = BUTT


# length, width, height in m, and BGR colour
KINDS = {"bottle_cap": (0.029, 0.028, 0.010, (190, 90, 30)), "can": (0.115, 0.060, 0.055, (40, 40, 190)),
         "bottle": (0.20, 0.064, 0.060, (215, 190, 150)), "cup": (0.09, 0.065, 0.060, (235, 235, 235)),
         "wrapper": (0.07, 0.045, 0.012, (30, 180, 220)), "stick": (0.11, 0.009, 0.004, (120, 165, 205))}


@dataclass
class Post:
    xy: np.ndarray
    radius: float = 0.06
    height: float = 0.8


class Sidewalk:
    """x in [0, length], y in [0, width]. Beyond y = width is a road 12 cm lower."""

    def __init__(self, length=6.0, width=2.0, n_butts=12, n_distractors=25, posts=(), seed=0, curb=0.12, n_other=0, groups=0):
        self.rng = np.random.default_rng(seed)
        self.length, self.width, self.curb, self.margin = length, width, curb, 1.2
        self.posts = [Post(np.array(p, float)) for p in posts]
        self.items: list[Item] = []
        lo, hi = np.array([0.5, 0.2]), np.array([length - 0.2, width - 0.2])
        centres = self.rng.uniform(lo + 0.2, hi - 0.2, (groups, 2)) if groups else None
        while len(self.items) < n_butts:
            xy = self.rng.uniform(lo, hi)
            if groups:                                      # butts gather at benches and bus stops
                xy = np.clip(self.rng.normal(centres[self.rng.integers(groups)], 0.25), lo, hi)
            far = all(np.linalg.norm(xy - b.xy) > 0.06 for b in self.items)
            if far and all(np.linalg.norm(xy - p.xy) > 0.55 for p in self.posts):
                self.items.append(Item(xy, self.rng.uniform(-np.pi / 2, np.pi / 2), self.rng.uniform(0.022, 0.045)))
        while len(self.items) < n_butts + n_other:
            xy = self.rng.uniform([0.5, 0.25], [length - 0.2, width - 0.25])
            if all(np.linalg.norm(xy - o.xy) > 0.18 for o in self.items) and \
                    all(np.linalg.norm(xy - p.xy) > 0.55 for p in self.posts):
                kind = str(self.rng.choice(list(KINDS)))
                l, w, h, _ = KINDS[kind]
                self.items.append(Item(xy, self.rng.uniform(-np.pi / 2, np.pi / 2), l, width=w, height=h, label=kind))
        self.ground = self._texture(n_distractors)
        self.image = self.ground.copy()
        for b in self.items:
            self._draw(b)

    def _noise(self, shape, scale):
        small = self.rng.normal(size=(int(shape[0] / scale) + 2, int(shape[1] / scale) + 2)).astype(np.float32)
        return cv2.resize(small, shape[::-1], interpolation=cv2.INTER_CUBIC)

    def _texture(self, n):
        shape = tuple(int(s / RES) for s in (self.length + 2 * self.margin, self.width + 2 * self.margin))
        g = 150 + 9 * self._noise(shape, 400) + 6 * self._noise(shape, 25) + 9 * self._noise(shape, 2.5)
        img = np.clip(g[..., None] * np.array([0.94, 0.98, 1.0], np.float32), 0, 255).astype(np.uint8)
        for x in np.arange(0, self.length + 1, 1.5):       # slab joints
            a, b = self._px([x, 0]), self._px([x, self.width])
            cv2.line(img, a, b, (75, 80, 82), 6, cv2.LINE_AA)
        road = self._px([0, self.width])[0]
        img[:, road:] = (img[:, road:] * 0.5).astype(np.uint8)
        for _ in range(n):                                  # leaves, pebbles and paper scraps
            c = self._px(self.rng.uniform([0, 0], [self.length, self.width]))
            col = [(40, 75, 110), (60, 110, 90), (110, 115, 120), (205, 210, 212)][self.rng.integers(4)]
            size = self.rng.integers(6, 30, 2).tolist()
            cv2.ellipse(img, c, size, float(self.rng.uniform(0, 180)), 0, 360, col, -1, cv2.LINE_AA)
        return img

    def _px(self, xy):
        """Texture column = y, row = x."""
        return tuple(int(round((v + self.margin) / RES)) for v in (xy[1], xy[0]))

    def _draw(self, b: Item):
        u, v = np.array([np.cos(b.yaw), np.sin(b.yaw)]), np.array([-np.sin(b.yaw), np.cos(b.yaw)])

        def quad(s0, s1, w=1.0, shift=0.0):
            p = [b.xy + u * s * b.length / 2 + v * (k * w * b.width / 2 + shift)
                 for s, k in ((s0, -1), (s1, -1), (s1, 1), (s0, 1))]
            return np.array([self._px(q) for q in p], np.int32)
        if b.label != BUTT:
            cv2.fillConvexPoly(self.image, quad(-1, 1), KINDS[b.label][3], cv2.LINE_AA)
            return
        cv2.fillConvexPoly(self.image, quad(-1, 1, 1.0, 0.003), (70, 74, 76), cv2.LINE_AA)
        split = 1 - 2 * min(0.9, 0.021 / b.length)
        cv2.fillConvexPoly(self.image, quad(-1, split), (222, 226, 228), cv2.LINE_AA)
        cv2.fillConvexPoly(self.image, quad(split, 1), (62, 128, 205), cv2.LINE_AA)
        cv2.fillConvexPoly(self.image, quad(split, 1, 0.3, -0.001), (100, 165, 232), cv2.LINE_AA)
        cv2.fillConvexPoly(self.image, quad(-1, -0.88), (50, 52, 55), cv2.LINE_AA)

    def take(self, b: Item):
        b.taken = True
        self.image = self.ground.copy()
        for o in self.items:
            if not o.taken:
                self._draw(o)

    def render(self, cam: Camera, pose, step=1) -> tuple[np.ndarray, np.ndarray]:
        """BGR image and depth (m along the optical axis) from the rover pose, every `step` pixels."""
        v, u = np.mgrid[0:cam.height:step, 0:cam.width:step].astype(np.float32)
        d = np.stack([(u + step / 2 - cam.c[0]) / cam.f, (v + step / 2 - cam.c[1]) / cam.f, np.ones_like(u)], -1)
        c, s = np.cos(pose[2]), np.sin(pose[2])
        Rw = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        d = d @ (Rw @ cam.R).T.astype(np.float32)
        o = np.append(to_map(pose, cam.t[:2]), cam.t[2] + BASE_Z).astype(np.float32)
        z = np.where(d[..., 2] < -1e-3, -o[2] / np.minimum(d[..., 2], -1e-3), np.inf)
        road = o[1] + z * d[..., 1] > self.width
        z = np.where(road, z * (o[2] + self.curb) / o[2], z)
        px = ((o[1] + z * d[..., 1] + self.margin) / RES).astype(np.float32)
        py = ((o[0] + z * d[..., 0] + self.margin) / RES).astype(np.float32)
        img = cv2.remap(self.image, px, py, cv2.INTER_LINEAR, borderValue=(90, 95, 95))
        for b in self.items:                                # top faces of tall items, sides are left out
            if b.taken or b.height < 0.01:
                continue
            t = (b.height - o[2]) / np.minimum(d[..., 2], -1e-3)
            x, y = o[0] + t * d[..., 0] - b.xy[0], o[1] + t * d[..., 1] - b.xy[1]
            c, s = np.cos(b.yaw), np.sin(b.yaw)
            hit = (np.abs(x * c + y * s) < b.length / 2) & (np.abs(y * c - x * s) < b.width / 2)
            z = np.where(hit, t, z)
            img[hit] = KINDS[b.label][3]
        for p in self.posts:
            m = o[:2] - p.xy
            a = (d[..., :2] ** 2).sum(-1)
            b = d[..., 0] * m[0] + d[..., 1] * m[1]
            disc = b * b - a * (m @ m - p.radius ** 2)
            t = (-b - np.sqrt(np.maximum(disc, 0))) / a
            h = o[2] + t * d[..., 2]
            hit = (disc > 0) & (t > 0) & (t < z) & (h < p.height) & (h > 0)
            z, img[hit] = np.where(hit, t, z), (60, 90, 60)
        return img, z.astype(np.float32)


class SimRover:
    """Kinematic rover with odometry drift, a camera mounted slightly off, and noisy images and depth."""

    def __init__(self, world: Sidewalk, pose, seed=0, mount_deg=0.15, mount_m=0.001, drift=0.015):
        self.world, self.rng = world, np.random.default_rng(seed)
        self.true = np.array(pose, float)
        self.odom = self.true.copy()
        self.scale = 1 + self.rng.normal(0, drift, 2)
        self.nominal = Camera.mast()
        self.cam = self.nominal.perturbed(np.radians(self.rng.normal(0, mount_deg, 3)), self.rng.normal(0, mount_m, 3))
        self.min_post = np.inf

    def drive(self, c: Command, dt: float):
        for pose, kv, kw in ((self.true, 1, 1), (self.odom, *self.scale)):
            w = (c.spin if c.v == 0 else c.w) * kw
            a = pose[2] + w * dt / 2
            pose[:2] += c.v * kv * dt * np.array([np.cos(a), np.sin(a)])
            pose[2] += w * dt
        for p in self.world.posts:
            self.min_post = min(self.min_post, np.linalg.norm(p.xy - self.true[:2]) - p.radius)

    def frame(self, image=True):
        """Depth is computed at quarter resolution, as real stereo depth is coarser than the colour image."""
        size = self.cam.width, self.cam.height
        z = self.world.render(self.cam, self.true, 4)[1]
        img = np.zeros((1, 1, 3), np.uint8)
        if image:
            img = self.world.render(self.cam, self.true)[0]
            img = cv2.add(img, cv2.randn(np.zeros(img.shape, np.int16), 0, 4), dtype=cv2.CV_8U)
        # Stereo noise grows with z^2 and is smooth over small patches (7.5 cm baseline, 800 px focal).
        n = self.rng.normal(0, 1, (z.shape[0] // 3 + 2, z.shape[1] // 3 + 2)).astype(np.float32)
        n = cv2.resize(n, z.shape[::-1], interpolation=cv2.INTER_LINEAR)
        z = z + n * 0.25 * z * z / (800 * 0.075)
        return img, cv2.resize(z, size, interpolation=cv2.INTER_NEAREST)

    def truth(self, b: Item) -> tuple[np.ndarray, float]:
        """True position and yaw in base_link."""
        yaw = (b.yaw - self.true[2] + np.pi / 2) % np.pi - np.pi / 2
        return np.append(to_base(self.true, b.xy), -BASE_Z), yaw


class TruthDetector:
    """Perfect boxes with pixel noise and misses, to test everything after the network quickly."""

    def __init__(self, rover: SimRover, noise=1.5, miss=0.1, false_rate=0.03, seed=0):
        self.r, self.noise, self.miss, self.false_rate = rover, noise, miss, false_rate
        self.rng = np.random.default_rng(seed)

    @staticmethod
    def _behind(eye, xy, post) -> bool:
        d = xy - eye
        k = np.clip((post.xy - eye) @ d / (d @ d), 0, 1)
        return np.linalg.norm(eye + k * d - post.xy) < post.radius + 0.03

    def __call__(self, image):
        out = []
        for b in self.r.world.items:
            if b.taken or self.rng.random() < self.miss:
                continue
            p, yaw = self.r.truth(b)
            eye = to_map(self.r.true, self.r.cam.t[:2])
            if any(self._behind(eye, b.xy, q) for q in self.r.world.posts):
                continue
            u = np.array([np.cos(yaw), np.sin(yaw), 0]) * b.length / 2
            v = np.array([-np.sin(yaw), np.cos(yaw), 0]) * b.width / 2
            c = p + [0, 0, b.height / 2]
            px, z = self.r.cam.project([c - u - v, c + u - v, c + u + v, c - u + v])
            if (z > 0).all() and (px > 0).all() and (px < [self.r.cam.width, self.r.cam.height]).all():
                out.append(Detection(px + self.rng.normal(0, self.noise, 2) + self.rng.normal(0, self.noise / 2, (4, 2)),
                                     float(self.rng.uniform(0.5, 0.95)), b.label))
        if self.rng.random() < self.false_rate:
            c = self.rng.uniform([200, 200], [self.r.cam.width - 200, self.r.cam.height - 200])
            out.append(Detection(c + np.array([[-15, -5], [15, -5], [15, 5], [-15, 5]]), 0.4))
        return out
