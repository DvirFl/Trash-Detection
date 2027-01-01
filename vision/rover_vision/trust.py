"""Is it trash? Turns detector scores into a probability, and decides between grab, look closer and leave."""
from __future__ import annotations

import json
from dataclasses import asdict, dataclass
from enum import StrEnum
from pathlib import Path

import numpy as np

from .types import Detection

AVOID = ("dog_poop",)                # never a grasp target, and the wheels stay off it


class Verdict(StrEnum):
    GRAB = "grab"
    LOOK = "look"                    # let the arm's camera decide first
    LEAVE = "leave"


def logit(c):
    c = np.clip(c, 0.01, 0.99)
    return np.log(c / (1 - c))


def fit(x, y, steps=50, ridge=1e-2) -> np.ndarray:
    """Logistic regression by Newton steps. x [n, k], y 0 or 1. Returns the offset, then one weight per column."""
    X = np.column_stack([np.ones(len(x)), x])
    w = np.zeros(X.shape[1])
    for _ in range(steps):
        p = 1 / (1 + np.exp(-X @ w))
        H = X.T @ (X * (p * (1 - p))[:, None]) + ridge * np.eye(len(w))
        w -= np.linalg.solve(H, X.T @ (p - y) + ridge * w)
    return w


@dataclass(frozen=True)
class Trust:
    """`mast` and `close` are logistic weights from scripts/close_look.py, on real photos."""
    mast: tuple = (0.0, 1.0)                 # offset, mast score
    close: tuple = (0.0, 0.5, 0.5)           # offset, mast score, arm camera score
    grab: float = 0.95                       # the target is at most 5 wrong grabs in 100
    look: float = 0.30                       # below this an arm's time is better spent elsewhere

    def p_mast(self, score: float) -> float:
        return float(1 / (1 + np.exp(-(self.mast[0] + self.mast[1] * logit(score)))))

    def p_close(self, mast_score: float, close_score: float) -> float:
        a, b, c = self.close
        return float(1 / (1 + np.exp(-(a + b * logit(mast_score) + c * logit(close_score)))))

    def verdict(self, p: float, looked=False, label="") -> Verdict:
        if label in AVOID or p < self.look:
            return Verdict.LEAVE
        return Verdict.GRAB if p >= self.grab else Verdict.LEAVE if looked else Verdict.LOOK

    def save(self, path):
        Path(path).write_text(json.dumps(asdict(self)))

    @classmethod
    def load(cls, path) -> "Trust":
        d = json.loads(Path(path).read_text())
        return cls(**{k: tuple(v) if isinstance(v, list) else v for k, v in d.items()})


def close_score(detector, image, point, size: float, item_px=(60, 120)) -> float:
    """Best score for an item at pixel `point`, `size` pixels long, averaged over zooms that show it `item_px` long.

    `image` is the arm camera's picture. The detector must have a low limit, about 0.05.
    """
    import cv2
    scores = []
    for px in item_px:
        half = 320 * size / px
        m = np.float32([[px / size, 0, 320 - point[0] * px / size], [0, px / size, 320 - point[1] * px / size]])
        view = cv2.warpAffine(image, m, (640, 640), flags=cv2.INTER_AREA if half > 320 else cv2.INTER_LINEAR,
                              borderValue=(114,) * 3)
        near: list[Detection] = [d for d in detector(view) if np.abs(d.centre - 320).max() < 0.5 * px]
        scores.append(max((d.confidence for d in near), default=0.01))
    return float(np.mean(scores))
