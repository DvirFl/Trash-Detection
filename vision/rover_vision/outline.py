"""Find a small item by its outline, when its place is already known within a centimetre or two. No trained model.

The ground around the expected place gives the normal colours and texture. What differs from them, near the middle, is the item.
"""
from __future__ import annotations

from dataclasses import dataclass
from itertools import combinations

import cv2
import numpy as np


@dataclass
class Outline:
    centre: np.ndarray               # px
    yaw: float                       # long axis, rad, in the picture
    length: float                    # px
    width: float
    score: float                     # 0..1, how well it stands out and fits the size


def find(image, expect, mm: float, size=(27.0, 8.0), reach=15.0, work=6.0, hand=None) -> Outline | None:
    """expect: pixel where the item should be. mm: pixels per mm there. size: length and width expected, mm.
    reach: how far off it may be, mm. work: pixels per mm used inside. hand: True where the robot's own hand covers the picture."""
    s, half = work / mm, int((reach + size[0]) * work)
    M = np.array([[s, 0, half - s * expect[0]], [0, s, half - s * expect[1]]], float)
    img = image if s >= 1 else cv2.GaussianBlur(image, (0, 0), 0.4 / s)
    img = cv2.warpAffine(img, M, (2 * half, 2 * half), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
    hid = None if hand is None else covered(hand, M, 2 * half, work)
    lab = cv2.cvtColor(img, cv2.COLOR_BGR2LAB).astype(np.float32)
    yy, xx = np.mgrid[-half:half, -half:half]
    r = np.hypot(xx, yy) / work
    best = None
    for light in (1.0, 0.25):                            # again with less weight on brightness, for shadows
        x = smooth(lab, 0.5 * work, hid) * np.array([light, 1.6, 1.6], np.float32)
        ground, near = r > reach, r < reach + size[0] / 2
        if hid is not None:
            ground, near = ground & ~hid, near & ~hid
            if ground.sum() < 200 or near.sum() < 200:
                return None
        away = distance(x, ground)
        if hid is not None:
            away[hid] = 0
        masks = [away > cut for cut in otsu_cuts(away[near])]
        if light == 1.0:
            masks += unions(x, near, hid)                # a white and a cork part, without the shadow beside them
        for m in masks:
            m = cv2.morphologyEx(m.astype(np.uint8), cv2.MORPH_OPEN, np.ones((int(.3 * work) | 1,) * 2, np.uint8))
            m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, disc(1.5 * work))
            if hid is not None:                          # parts on both sides of a finger belong together
                wide = cv2.morphologyEx(cv2.resize(m, None, fx=1 / 3, fy=1 / 3, interpolation=cv2.INTER_AREA), cv2.MORPH_CLOSE, disc(7 / 3 * work))
                wide = cv2.resize(wide, m.shape[::-1], interpolation=cv2.INTER_NEAREST)          # a third of the size: coarse is enough, and fast
                m = np.where(hid, wide, m)
            cut = cv2.morphologyEx(m, cv2.MORPH_OPEN, disc(size[1] / 2 * work))        # without what only touches: a butt, a leaf, grass
            for c in (c for t in (m, cut) for c in cv2.findContours(t, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]):
                o = judge(c, away, half, work, size, reach, hid, x)
                if o and (best is None or o.score > best.score):
                    best = o
    if best is None:
        return None
    best.centre = (best.centre - M[:, 2]) / s
    best.length, best.width = best.length / s, best.width / s
    return best


class Follow:
    """Keeps hold of an item while the camera moves: compares each picture with the first one, at the size known from the height.

    Brightness is evened out first, so that moving shadows and exposure changes matter less.
    """

    def __init__(self, image, centre, mm: float, size=30.0, work=5.0, hand=None):
        """hand: True where the robot's own hand covers the picture, the same in every picture."""
        self.size, self.work, self.hand = size, work, hand
        self.first, self.free = self._patch(image, centre, mm, size)

    def _patch(self, image, centre, mm, size):
        """The view around `centre`, and where it is not hidden by the hand (None without a hand)."""
        s, half = self.work / mm, int(size / 2 * self.work)
        img = image if s >= 1 else cv2.GaussianBlur(image, (0, 0), 0.4 / s)
        M = np.array([[s, 0, half - s * centre[0]], [0, s, half - s * centre[1]]], float)
        lab = cv2.cvtColor(cv2.warpAffine(img, M, (2 * half, 2 * half), borderMode=cv2.BORDER_REFLECT), cv2.COLOR_BGR2LAB).astype(np.float32)
        hid = None if self.hand is None else covered(self.hand, M, 2 * half, self.work)
        light = smooth(lab[..., 0], 0.6 * self.work, hid) - smooth(lab[..., 0], 5 * self.work, hid)
        lab[..., 0] = np.clip(light, -40, 40)
        if hid is None:
            return lab, None
        if hid.all():
            return lab, ~hid
        lab[hid] = np.median(lab[~hid], axis=0)              # the hand must not attract the match
        return lab, ~hid

    def update(self, image, guess, mm: float, reach=6.0) -> tuple[np.ndarray, float]:
        """New centre in px and how alike it looks (-1..1). guess: where it should be. reach: mm to search around that."""
        view, _ = self._patch(image, guess, mm, self.size + 2 * reach)
        free = None if self.free is None else self.free.astype(np.float32)
        if free is not None and free.sum() < 50:
            return np.asarray(guess, float), 0.0
        fit = sum(w * np.nan_to_num(cv2.matchTemplate(view[..., k].copy(), self.first[..., k].copy(), cv2.TM_CCOEFF_NORMED, mask=free), posinf=0, neginf=0)
                  for k, w in enumerate((0.4, 0.3, 0.3)))
        _, best, _, (x, y) = cv2.minMaxLoc(fit)

        def peak(a, b, c):                                   # below one pixel, from a parabola
            return 0.0 if 2 * b - a - c <= 0 else float(np.clip((c - a) / (2 * (2 * b - a - c)), -0.5, 0.5))
        dx = peak(*fit[y, x - 1:x + 2]) if 0 < x < fit.shape[1] - 1 else 0.0
        dy = peak(*fit[y - 1:y + 2, x]) if 0 < y < fit.shape[0] - 1 else 0.0
        mid = (np.array(fit.shape[::-1]) - 1) / 2
        return np.asarray(guess, float) + (np.array([x + dx, y + dy]) - mid) / self.work * mm, float(best)


def distance(x, ground, k=4) -> np.ndarray:
    """How far each pixel is from the ground's usual colours, in standard deviations of the nearest of `k` groups."""
    p = x[ground]
    p = p[np.random.default_rng(0).choice(len(p), min(len(p), 4000), replace=False)]
    cv2.setRNGSeed(0)
    _, lab, mid = cv2.kmeans(p, k, None, (cv2.TERM_CRITERIA_MAX_ITER, 15, 0), 1, cv2.KMEANS_PP_CENTERS)
    out = np.full(x.shape[:2], np.inf, np.float32)
    for i in range(k):
        q = p[lab.ravel() == i]
        if len(q) < 0.05 * len(p):                       # a rare colour may be the item itself, or another one
            continue
        C = np.cov(q.T) + np.eye(3) * 6.0
        d = x - mid[i]
        out = np.minimum(out, np.einsum("...i,ij,...j->...", d, np.linalg.inv(C).astype(np.float32), d))
    return np.sqrt(out)


def otsu_cuts(v):
    t = cv2.threshold(np.clip(v * 20, 0, 255).astype(np.uint8).reshape(-1, 1), 0, 255, cv2.THRESH_OTSU)[0] / 20
    return [c for c in (0.75 * t, t, 1.3 * t) if c > 1.0]


def covered(hand, M, n, work, margin=0.7):
    """The hand's pixels in find's own view, `margin` mm wider, and everything outside the picture."""
    seen = cv2.warpAffine((~np.asarray(hand, bool)).astype(np.uint8), M, (n, n), flags=cv2.INTER_AREA, borderValue=0)
    return cv2.erode(seen, np.ones((2 * int(np.ceil(margin * work)) + 1,) * 2, np.uint8), borderValue=0) == 0


def smooth(x, sigma, hid=None):
    """Blur that leaves the hidden pixels out."""
    if hid is None:
        return cv2.GaussianBlur(x, (0, 0), sigma)
    w = (~hid).astype(np.float32)
    many = (slice(None), slice(None), None)[:x.ndim]
    return cv2.GaussianBlur(x * w[many], (0, 0), sigma) / np.maximum(cv2.GaussianBlur(w, (0, 0), sigma), 1e-3)[many]


def unions(x, near, hid=None, k=6, most=2) -> list[np.ndarray]:
    """Groups of similar colour near the item, alone and joined in pairs."""
    p = x[near]
    p = p[np.random.default_rng(1).choice(len(p), min(len(p), 4000), replace=False)]
    cv2.setRNGSeed(1)
    mid = cv2.kmeans(p, k, None, (cv2.TERM_CRITERIA_MAX_ITER, 15, 0), 1, cv2.KMEANS_PP_CENTERS)[2]
    group = np.argmin([((x - q) ** 2).sum(-1) for q in mid], axis=0)
    if hid is not None:
        group[hid] = -1
    return [np.isin(group, c) for n in range(1, most + 1) for c in combinations(range(k), n)]


def disc(size) -> np.ndarray:
    return cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (int(size) | 1,) * 2)


def run(hid, start, step) -> float:
    """How many px the hand covers from `start` on, along the unit vector `step`."""
    n, p = 0, np.asarray(start, float)
    while 0 <= p[0] < hid.shape[1] and 0 <= p[1] < hid.shape[0] and hid[int(p[1]), int(p[0])]:
        n, p = n + 1, p + step
    return float(n)


def judge(c, away, half, work, size, reach, hid=None, x_lab=None) -> Outline | None:
    (x, y), (w, h), a = cv2.minAreaRect(c)
    if w < h:
        w, h, a = h, w, a + 90
    if hid is not None and w < size[0] * work:           # an end under the hand: the item goes on there, up to its usual length
        u = np.array([np.cos(np.radians(a)), np.sin(np.radians(a))])
        probe = np.array([x, y]) + np.outer([-1, 1], u) * (w / 2 + work)
        room = np.array([run(hid, p, d * u) for p, d in zip(probe, (-1, 1))])      # no further than the hand covers
        more = np.minimum(room, (size[0] * work - w) * room / max(room.sum(), 1e-6))
        if more.any():
            x, y = np.array([x, y]) + (more[1] - more[0]) / 2 * u
            part, w = w / (w + more.sum()), w + more.sum()
        else:
            part = 1.0
    else:
        part = 1.0
    off = np.hypot(x - half, y - half) / work
    L, W, area = w / work, h / work, cv2.contourArea(c) / work ** 2
    if off > reach or area < 0.25 * size[0] * size[1] * max(part, 0.6) or not 0.4 < L / size[0] < 1.7 or not 0.5 < W / size[1] < 2.2:
        return None
    m = np.zeros(away.shape, np.uint8)
    cv2.drawContours(m, [c], -1, 1, -1)
    ring = cv2.dilate(m, np.ones((int(2 * work),) * 2, np.uint8)) - m
    if hid is not None:
        m, ring = m * ~hid, ring * ~hid
        if m.sum() < 0.15 * size[0] * size[1] * work ** 2 or not ring.any():
            return None
    out = float(np.median(away[m > 0]) - np.median(away[ring > 0]))
    fill = area / max(L * W * part, 1e-6) * part ** 0.5
    score = (1 - np.exp(-out / 3)) * fill * np.exp(-0.5 * (np.log(L / size[0]) / 0.35) ** 2 - 0.5 * (np.log(W / size[1]) / 0.4) ** 2
                                                   - 0.5 * (off / (0.8 * reach)) ** 2)
    if x_lab is not None:                                # darker than its surroundings but of the same colour: a shadow or a joint
        d = np.median(x_lab[m > 0], axis=0) - np.median(x_lab[ring > 0], axis=0)
        if d[0] < -12 and np.hypot(*d[1:]) < 0.5 * -d[0]:
            score *= 0.3
    return Outline(np.array([x, y]), float(np.radians(a)), w, h, float(score))


@dataclass
class Filter:
    at: float                        # where to put the needles, along the butt: 0 = first short side of the box, 1 = the other
    end: int                         # -1 the filter is at 0, +1 at 1, 0 not known or filter all along
    sure: bool                       # False: no sign of a filter, `at` is the middle


def strip_of(image, corners, n=60, across=7):
    """The box's middle band as an upright strip [across, n], and the ends of its long axis in px."""
    e = np.asarray(corners, float)
    long_first = np.linalg.norm(e[1] - e[0]) > np.linalg.norm(e[2] - e[1])
    a, b = ((e[0] + e[3]) / 2, (e[1] + e[2]) / 2) if long_first else ((e[0] + e[1]) / 2, (e[2] + e[3]) / 2)
    side = (e[3] - e[0] if long_first else e[1] - e[0]) * 0.25
    s, w = np.meshgrid((np.arange(n) + 0.5) / n, np.linspace(-1, 1, across))
    px = (a + s[..., None] * (b - a) + w[..., None] * side).astype(np.float32)
    k = np.linalg.norm(b - a) / n
    img = image if k <= 1.5 else cv2.GaussianBlur(image, (0, 0), 0.4 * k)
    return cv2.remap(img, px[..., 0], px[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE), a, b


def filter_part(image, corners, hand=None) -> Filter:
    """Which part of a butt is the filter: cork colour against white paper, or the end away from ash. hand: True where it is covered."""
    strip, *_ = strip_of(image, corners)
    if hand is not None:                                     # covered places take the colour of the nearest free one along the butt
        free = strip_of((~np.asarray(hand, bool)).astype(np.uint8) * 255, corners)[0] > 250
        seen = np.flatnonzero(free.sum(0) >= 2)
        if len(seen) < 0.4 * strip.shape[1]:
            return Filter(0.5, 0, False)
        for k in range(strip.shape[1]):
            near = seen[np.argmin(np.abs(seen - k))]
            rows = np.flatnonzero(free[:, near])
            strip[:, k] = np.median(strip[rows, near], axis=0)
    hsv = cv2.cvtColor(strip, cv2.COLOR_BGR2HSV).astype(float)
    hue, sat, val = (np.median(hsv[..., k], 0) for k in range(3))
    n = len(val)
    bright = max(np.percentile(val, 80), 1.0)
    cork = (hue > 4) & (hue < 32) & (sat > 60) & (val > 0.3 * bright)
    dark = val < 0.5 * bright
    cork = cv2.morphologyEx(cork.astype(np.uint8)[None], cv2.MORPH_CLOSE, np.ones((1, 9), np.uint8))[0] > 0
    edges = np.flatnonzero(np.diff(np.r_[0, cork.astype(int), 0]))
    runs = sorted(zip(edges[::2], edges[1::2]), key=lambda r: r[0] - r[1])
    if runs and runs[0][1] - runs[0][0] >= 0.3 * n:
        lo, hi = runs[0]
        before, after = lo / n, 1 - hi / n
        end = 0 if abs(before - after) < 0.08 else 1 if before > after else -1
        if end == 0:
            burnt = dark[:n // 8].mean() - dark[-n // 8:].mean()
            end = int(np.sign(burnt)) if abs(burnt) > 0.4 else 0
        return Filter((lo + hi) / 2 / n, end, True)
    first, last = dark[:n // 5].mean(), dark[-n // 5:].mean()
    if abs(first - last) > 0.35:                             # white filter with an ash end
        end = 1 if first > last else -1
        return Filter(0.5 + 0.15 * end, end, True)
    return Filter(0.5, 0, False)
