"""Is it a butt? Looks at what the tip camera's outline holds, just before the grab.

The model is two small networks that vote, trained by scripts/train_check.py on real photos. It answers with a number: above `Limits.yes`
it is a butt, below `Limits.no` it is not. By default both are the same, so one look decides. With `TWO_LOOKS` there is a gap between them, in which
the arm should look again from the other side and pass the first number on as `before`. In the simulation that took 7 s and hardly helped.
"""
from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum
from pathlib import Path

import cv2
import numpy as np

MODEL = Path(__file__).parents[1] / "models" / "butt_check.onnx"
SIDE, MM = 128, 40.0                     # px and mm: the cut-out picture
GREY = 114                               # where the hand covers it


class Answer(StrEnum):
    YES = "yes"
    NO = "not a butt"
    UNSURE = "not sure that it is a butt"


@dataclass(frozen=True)
class Limits:
    """From cross-validation on the training photos: 3 % of real butts score below -2.73, 5 % below -2.15 and 10 % below -0.90."""
    no: float = -2.73
    both: float = -2.15                  # for the mean of two looks
    yes: float = -2.73

    def answer(self, score: float, before: float | None = None) -> Answer:
        if before is not None:
            return Answer.YES if (score + before) / 2 > self.both else Answer.NO
        return Answer.YES if score > self.yes else Answer.NO if score < self.no else Answer.UNSURE


TWO_LOOKS = Limits(yes=-0.90)


def chip(image, centre, yaw: float, mm: float, hand=None) -> np.ndarray:
    """The item, level and in the middle. centre in px, yaw in the picture, mm: px per mm there, hand: True where the hand covers the picture."""
    k = SIDE / (MM * mm)
    c, s = np.cos(yaw) * k, np.sin(yaw) * k
    M = np.array([[c, s, SIDE / 2 - c * centre[0] - s * centre[1]], [-s, c, SIDE / 2 + s * centre[0] - c * centre[1]]])
    img = image if k >= 1 else cv2.GaussianBlur(image, (0, 0), 0.4 / k)
    out = cv2.warpAffine(img, M, (SIDE, SIDE), flags=cv2.INTER_LINEAR, borderValue=(GREY,) * 3)
    if hand is not None:
        out[cv2.warpAffine((~np.asarray(hand, bool)).astype(np.uint8) * 255, M, (SIDE, SIDE)) < 250] = GREY
    return out


class ButtCheck:
    """`check(image, centre, yaw, mm, hand)` -> score. Give it to `Picker`."""

    def __init__(self, path=MODEL, threads=1):
        import onnxruntime as ort
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = threads
        self.net = ort.InferenceSession(str(path), opts, providers=["CPUExecutionProvider"])

    def __call__(self, image, centre, yaw: float, mm: float, hand=None) -> float:
        return float(self.scores(chip(image, centre, yaw, mm, hand)[None])[0])

    def scores(self, chips) -> np.ndarray:
        """chips: [n, 128, 128, 3], BGR."""
        x = np.ascontiguousarray(np.asarray(chips)[..., ::-1].transpose(0, 3, 1, 2)).astype(np.float32) / 255
        return self.net.run(None, {"chips": x})[0]
