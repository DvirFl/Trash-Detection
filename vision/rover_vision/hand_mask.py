"""Where the robot's own hand covers the tip camera's picture, from pictures of the empty hand over changing ground.

    mask = hand_mask(pictures)                 # 10 or more, the hand open, each over another piece of ground
    camera = replace(camera, hand=mask)        # Picker then leaves these pixels out
"""
from __future__ import annotations

import cv2
import numpy as np


def hand_mask(pictures, least=0.002) -> np.ndarray:
    """True where the picture stays the same while the ground changes. Take the pictures in even light, at least 60 mm up, with the
    ground moving by a few cm each time. least: share of the picture below which a patch is noise."""
    lab = np.stack([cv2.cvtColor(cv2.GaussianBlur(p, (0, 0), 1.5), cv2.COLOR_BGR2LAB) for p in pictures]).astype(np.float32)
    if len(lab) < 6:
        raise ValueError("at least 6 pictures over different ground")
    middle = np.median(lab, axis=0)
    moves = np.percentile(np.linalg.norm(lab - middle, axis=-1), 75, axis=0)         # a few odd pictures don't count
    size = np.log(np.clip(moves, 0.3, 60))                                           # by ratio: even ground moves little, but more than noise
    low, span = size.min(), max(np.ptp(size), 1e-6)
    cut = low + cv2.threshold(((size - low) / span * 255).astype(np.uint8), 0, 255, cv2.THRESH_OTSU)[0] / 255 * span
    still = cv2.morphologyEx((size < cut).astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    still = cv2.morphologyEx(still, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    n, label, stats, _ = cv2.connectedComponentsWithStats(still)
    big = [i for i in range(1, n) if stats[i, cv2.CC_STAT_AREA] > least * still.size]
    if stats[big, cv2.CC_STAT_AREA].sum() > 0.7 * still.size:
        raise ValueError("most of the picture never changes: use ground with more texture, and move further between pictures")
    return cv2.dilate(np.isin(label, big).astype(np.uint8), np.ones((5, 5), np.uint8)) > 0
