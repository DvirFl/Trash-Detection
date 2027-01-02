"""Collect the images worth labelling. Every grasp is a free label: a picked item was real, and an
empty grab or a vanished track marks a likely mistake."""
from __future__ import annotations

import json
import time
from pathlib import Path

import cv2
import numpy as np

from .types import Detection, Outcome


class SampleLog:
    def __init__(self, folder, size=640, unsure=(0.15, 0.55), max_per_minute=20):
        self.folder, self.size, self.unsure, self.rate = Path(folder), size, unsure, max_per_minute
        self.folder.mkdir(parents=True, exist_ok=True)
        self.recent: list[float] = []
        self.n = 0

    def _save(self, image, det: Detection, reason: str, all_dets, now: float):
        h, w = image.shape[:2]
        x, y = np.clip(det.centre - self.size / 2, 0, np.maximum(0, [w - self.size, h - self.size])).astype(int)
        name = f"{int(now * 1000):013d}_{self.n:05d}_{reason}"
        self.n += 1
        cv2.imwrite(str(self.folder / f"{name}.jpg"), image[y:y + self.size, x:x + self.size])
        boxes = [{"corners": (d.corners - [x, y]).tolist(), "confidence": d.confidence, "label": d.label}
                 for d in all_dets if (np.abs(d.centre - [x, y] - self.size / 2) < self.size / 2).all()]
        (self.folder / f"{name}.json").write_text(json.dumps(
            {"reason": reason, "boxes": boxes, "target": (det.corners - [x, y]).tolist(), "reviewed": False}))

    def frame(self, image, dets, now=None):
        """Keep crops the model is unsure about, at a limited rate."""
        now = time.time() if now is None else now
        self.recent = [t for t in self.recent if now - t < 60]
        for d in dets:
            if self.unsure[0] <= d.confidence <= self.unsure[1] and len(self.recent) < self.rate:
                self._save(image, d, "unsure", dets, now)
                self.recent.append(now)
                break

    def left(self, image, det, dets=(), now=None):
        """An item the rover was not sure enough to pick up. These are the most useful ones to label."""
        self._save(image, det, "left", dets or [det], time.time() if now is None else now)

    def grasp(self, image, det, outcome: Outcome, dets=(), now=None):
        reason = "picked" if outcome == Outcome.SUCCESS else str(outcome)
        self._save(image, det, reason, dets or [det], time.time() if now is None else now)
