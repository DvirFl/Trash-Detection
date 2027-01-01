"""Find a small item by its outline, when its place is already known within a centimetre or two. No trained model.

The ground around the expected place gives the normal colours and texture. What differs from them, near the middle, is the item.
"""
from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class Outline:
    centre: np.ndarray               # px
    yaw: float                       # long axis, rad, in the picture
    length: float                    # px
    width: float
    score: float                     # 0..1, how well it stands out and fits the size


def find(image, expect, mm: float, size=(27.0, 8.0), reach=15.0, work=6.0) -> Outline | None:
    """expect: pixel where the item should be. mm: pixels per mm there. size: length and width expected, mm.
    reach: how far off it may be, mm. work: pixels per mm used inside."""
    s, half = work / mm, int((reach + size[0]) * work)
    M = np.array([[s, 0, half - s * expect[0]], [0, s, half - s * expect[1]]], float)
    img = image if s >= 1 else cv2.GaussianBlur(image, (0, 0), 0.4 / s)
    img = cv2.warpAffine(img, M, (2 * half, 2 * half), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
    lab = cv2.cvtColor(img, cv2.COLOR_BGR2LAB).astype(np.float32)
    yy, xx = np.mgrid[-half:half, -half:half]
    r = np.hypot(xx, yy) / work
    best = None
    for light in (1.0, 0.25):                            # again with less weight on brightness, for shadows
        x = cv2.GaussianBlur(lab, (0, 0), 0.5 * work) * np.array([light, 1.6, 1.6], np.float32)
        away = distance(x, r > reach)
        for cut in otsu_cuts(away[r < reach + size[0] / 2]):
            m = cv2.morphologyEx((away > cut).astype(np.uint8), cv2.MORPH_OPEN, np.ones((int(.3 * work) | 1,) * 2, np.uint8))
            m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (int(1.5 * work) | 1,) * 2))
            for c in cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
                o = judge(c, away, half, work, size, reach)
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

    def __init__(self, image, centre, mm: float, size=30.0, work=5.0):
        self.size, self.work = size, work
        self.first = self._patch(image, centre, mm, size)

    def _patch(self, image, centre, mm, size):
        s, half = self.work / mm, int(size / 2 * self.work)
        img = image if s >= 1 else cv2.GaussianBlur(image, (0, 0), 0.4 / s)
        M = np.array([[s, 0, half - s * centre[0]], [0, s, half - s * centre[1]]], float)
        lab = cv2.cvtColor(cv2.warpAffine(img, M, (2 * half, 2 * half), borderMode=cv2.BORDER_REFLECT), cv2.COLOR_BGR2LAB).astype(np.float32)
        light = cv2.GaussianBlur(lab[..., 0], (0, 0), 0.6 * self.work) - cv2.GaussianBlur(lab[..., 0], (0, 0), 5 * self.work)
        lab[..., 0] = np.clip(light, -40, 40)
        return lab

    def update(self, image, guess, mm: float, reach=6.0) -> tuple[np.ndarray, float]:
        """New centre in px and how alike it looks (-1..1). guess: where it should be. reach: mm to search around that."""
        view = self._patch(image, guess, mm, self.size + 2 * reach)
        fit = sum(w * cv2.matchTemplate(view[..., k].copy(), self.first[..., k].copy(), cv2.TM_CCOEFF_NORMED)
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


def judge(c, away, half, work, size, reach) -> Outline | None:
    (x, y), (w, h), a = cv2.minAreaRect(c)
    if w < h:
        w, h, a = h, w, a + 90
    off = np.hypot(x - half, y - half) / work
    L, W, area = w / work, h / work, cv2.contourArea(c) / work ** 2
    if off > reach or area < 0.25 * size[0] * size[1] or not 0.4 < L / size[0] < 1.7 or not 0.5 < W / size[1] < 2.2:
        return None
    m = np.zeros(away.shape, np.uint8)
    cv2.drawContours(m, [c], -1, 1, -1)
    ring = cv2.dilate(m, np.ones((int(2 * work),) * 2, np.uint8)) - m
    out = float(np.median(away[m > 0]) - np.median(away[ring > 0]))
    fill = area / max(L * W, 1e-6)
    score = (1 - np.exp(-out / 3)) * fill * np.exp(-0.5 * (np.log(L / size[0]) / 0.35) ** 2 - 0.5 * (np.log(W / size[1]) / 0.4) ** 2
                                                   - 0.5 * (off / (0.8 * reach)) ** 2)
    return Outline(np.array([x, y]), float(np.radians(a)), w, h, float(score))
